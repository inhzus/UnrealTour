#include "TourVfxQuadMeshComponent.h"
#include "TourWeatherSubsystem.h"
#include "../HUD/TourDisplayInternal.h"
#include "../Menu/TourLocalization.h"
#include "../Menu/TourMenuModel.h"
#include "../Mode/TourMenuPrewarmer.h"
#include "../TourSettings.h"
#include "../Track/TourTrackRegistry.h"
#include "../Track/TourTrackWetness.h"
#include "../Vehicle/TourCarBody.h"
#include "Camera/CameraComponent.h"
#include "Engine/World.h"
#include "Framework/Application/SlateApplication.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionCustom.h"
#include "Materials/MaterialExpressionSceneTexture.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/AutomationTest.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace TourPerf12Guardrails
{
	// P1.2-A1: Calibrated zero-degradation Epic reflection/GI/local-VSM CVar expectations.
	inline constexpr int32 ExpectedEpicSsrNumSamples            = 2;
	inline constexpr int32 ExpectedEpicBilateralNumSamples      = 2;
	inline constexpr int32 ExpectedEpicHitLightingForceOpaque   = 1;     // Perf 2.3 Wave 2.3A: on-track Epic ForceOpaque=1 (Showroom & Cine keep 0)
	inline constexpr int32 ExpectedEpicShadowTranslucencyMode   = 0;
	inline constexpr int32 ExpectedEpicHiZMaxIterations         = 50;
	inline constexpr int32 ExpectedEpicHiZMinOccupancy          = 0;
	inline constexpr float ExpectedEpicRtCullRadiusCm           = 26000.0f;
	inline constexpr float ExpectedEpicRtCullAngleDeg           = 1.0f;
	inline constexpr int32 ExpectedEpicRadianceCacheEnable      = 1;
	inline constexpr float ExpectedEpicRadianceCacheMinRough    = 0.18f; // Perf 2.3 Wave 2.3A: overlaps MaxRoughnessToTraceClamp=0.36 (>= 0.16 anti-darkening floor)
	inline constexpr float MinSafeRadianceCacheMinRoughness     = 0.16f; // strictly forbids aggressive 0.10 darkening
	inline constexpr float ExpectedEpicRadianceCacheMaxRough    = 0.38f;
	inline constexpr float ExpectedEpicRadianceCacheMinDistCm   = 200.0f;
	inline constexpr float ExpectedEpicRadianceCacheMaxDistCm   = 800.0f;
	inline constexpr float ExpectedEpicVsmLocalLodBias          = 2.0f;
	inline constexpr float ExpectedEpicVsmLocalMovingLodBias    = 2.0f;
	inline constexpr float ExpectedCineVsmLocalLodBias          = 0.0f;
	inline constexpr float ExpectedCineVsmLocalMovingLodBias    = 0.0f;

	inline constexpr int32 ExpectedCineBilateralNumSamples      = 4;
	inline constexpr int32 ExpectedCineHitLightingForceOpaque   = 0;
	inline constexpr int32 ExpectedCineShadowTranslucencyMode   = 1;
	inline constexpr int32 ExpectedCineHiZMaxIterations         = 50;
	inline constexpr int32 ExpectedCineHiZMinOccupancy          = 0;
	inline constexpr int32 ExpectedCineRadianceCacheEnable      = 0;

	// P1.2-B1: Unlit compact VFX quad update verification parameters.
	inline constexpr int32 TestTotalVfxQuads                    = 16;
	inline constexpr int32 TestAutoActiveVfxQuads               = 5;
	inline constexpr int32 TestExplicitActiveVfxQuads           = 3;
	inline constexpr double TestQuadSpacingCm                   = 200.0;
	inline constexpr double TestQuadHalfSizeCm                  = 40.0;

	// P1.2-B3: Async vs sync 20 Hz PDE determinism verification parameters.
	inline constexpr int32 TestAsyncPdeStepCount                = 10;
	inline constexpr float TestSubStepDeltaS                    = 0.012f; // s, 83 FPS non-step frame
	inline constexpr float TestStepTriggerDeltaS                = 0.05f;  // s, exact 20 Hz step trigger
	inline constexpr float TestSeedWetness01                    = 0.92f;
	inline constexpr float TestSeedBaseDepthMm                  = 0.45f;
	inline constexpr float TestSeedBasinFillFrac                = 0.70f;
	inline constexpr float TestSeedOrganicAmpMm                 = 0.65f;
	inline constexpr float TestRainRateMmPerHr                  = 24.0f;
	inline constexpr int32 TestWetnessWheelCarCount             = 4;
	inline constexpr double TestWheelSpeedMps                   = 52.0;
	inline constexpr double TestWheelLoadN                      = 3800.0;
	inline constexpr double TestWheelWidthM                     = 0.31;
	inline constexpr float TestWheelTreadDepthMm                = 5.5f;
	inline constexpr float TestWheelVoidFrac                    = 0.34f;
	inline constexpr double TestWheelTreadTempC                 = 74.0;

	// P1.2-C: Single-element FShapedGlyphSequence HUD parity & batching constants.
	inline constexpr int32 ExpectedShapedSeqCacheSlots          = 128;
	inline constexpr int32 ExpectedShapedRunCacheSlots          = 64;
	inline constexpr int32 MinElementReductionRatio             = 4;      // <= 1/4 legacy element count
	inline constexpr float ExactCoordParityTolerancePx          = 0.0f;   // 0.000 px error

	// P1.2-D1: Uncooked Menu prewarmer throttling expectations.
	inline constexpr int32 ExpectedUncookedBatchSize            = 1;
	inline constexpr int32 ExpectedUncookedMaxInFlight          = 1;
	inline constexpr double ExpectedUncookedStartDelaySec       = 10.0;
	inline constexpr int32 ExpectedUncookedCooldownFrames       = 2;
	inline constexpr float ExpectedUncookedDtGuardSec           = 0.016f;
	inline constexpr float ExpectedUncookedTimeLimitMs          = 1.5f;
	inline constexpr double TestMenuOpeningClockSec             = 0.50;   // s, inside uncooked opening defer window
	inline constexpr float TestMenuNominalDtSec                 = 0.012f; // s
} // namespace TourPerf12Guardrails

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPerf12GuardrailTest, "UnrealTour.Perf12.Guardrails",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPerf12GuardrailTest::RunTest(const FString&)
{
	using namespace TourPerf12Guardrails;

	// =========================================================================
	// 1. P1.2-A1: DefaultScalability.ini calibrated zero-degradation reflection/GI CVars
	// =========================================================================
	{
		FConfigFile ScalabilityIni;
		ScalabilityIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultScalability.ini"));
		FConfigFile EngineIni;
		EngineIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultEngine.ini"));

		int32 EpicSsrSamples = 0, EpicBilatSamples = 0, EpicForceOpaque = -1, EpicShadowTrans = -1;
		int32 EpicHiZIter = 0, EpicHiZMinOcc = -1, EpicRadCache = -1;
		float EpicCullRadius = 0.f, EpicCullAngle = 0.f;
		float EpicMinRough = 0.f, EpicMaxRough = 0.f, EpicMinDist = 0.f, EpicMaxDist = 0.f;

		TestTrue(TEXT("P1.2-A1: ReflectionQuality@3 ScreenSpaceReconstruction.NumSamples == 2"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.ScreenSpaceReconstruction.NumSamples"), EpicSsrSamples)
			&& EpicSsrSamples == ExpectedEpicSsrNumSamples);
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@3 BilateralFilter.NumSamples == 2"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.BilateralFilter.NumSamples"), EpicBilatSamples)
			&& EpicBilatSamples == ExpectedEpicBilateralNumSamples);
		TestTrue(TEXT("P1.2-A1/P2.3A: ReflectionQuality@3 HitLighting.ForceOpaque == 1 (on-track opaque GT3 shells; Showroom & Cine keep 0)"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.HardwareRayTracing.HitLighting.ForceOpaque"), EpicForceOpaque)
			&& EpicForceOpaque == ExpectedEpicHitLightingForceOpaque);
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@3 HitLighting.ShadowTranslucencyMode == 0"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.HardwareRayTracing.HitLighting.ShadowTranslucencyMode"), EpicShadowTrans)
			&& EpicShadowTrans == ExpectedEpicShadowTranslucencyMode);
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@3 HierarchicalScreenTraces.MaxIterations == 50"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.HierarchicalScreenTraces.MaxIterations"), EpicHiZIter)
			&& EpicHiZIter == ExpectedEpicHiZMaxIterations);
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@3 HierarchicalScreenTraces.MinimumOccupancy == 0"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.HierarchicalScreenTraces.MinimumOccupancy"), EpicHiZMinOcc)
			&& EpicHiZMinOcc == ExpectedEpicHiZMinOccupancy);
		TestTrue(TEXT("P1.2-A1: DefaultEngine [SystemSettings] r.RayTracing.Culling.Radius == 26000"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.RayTracing.Culling.Radius"), EpicCullRadius)
			&& FMath::IsNearlyEqual(EpicCullRadius, ExpectedEpicRtCullRadiusCm, 1.e-3f));
		TestTrue(TEXT("P1.2-A1: DefaultEngine [SystemSettings] r.RayTracing.Culling.Angle == 1.0"),
			EngineIni.GetFloat(TEXT("SystemSettings"), TEXT("r.RayTracing.Culling.Angle"), EpicCullAngle)
			&& FMath::IsNearlyEqual(EpicCullAngle, ExpectedEpicRtCullAngleDeg, 1.e-4f));
		// Guard against placing non-ECVF_Scalability r.RayTracing.Culling.* inside DefaultScalability.ini.
		float IgnoredCullVal = 0.f;
		TestFalse(TEXT("P1.2-A1: DefaultScalability.ini never contains non-ECVF_Scalability r.RayTracing.Culling.Radius"),
			ScalabilityIni.GetFloat(TEXT("ReflectionQuality@3"), TEXT("r.RayTracing.Culling.Radius"), IgnoredCullVal));
		TestFalse(TEXT("P1.2-A1: DefaultScalability.ini never contains non-ECVF_Scalability r.RayTracing.Culling.Angle"),
			ScalabilityIni.GetFloat(TEXT("ReflectionQuality@3"), TEXT("r.RayTracing.Culling.Angle"), IgnoredCullVal));
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@3 RadianceCache == 1"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.RadianceCache"), EpicRadCache)
			&& EpicRadCache == ExpectedEpicRadianceCacheEnable);
		TestTrue(TEXT("P1.2-A1/P2.3A: ReflectionQuality@3 RadianceCache.MinRoughness == 0.18 (>= 0.16 anti-darkening guard)"),
			ScalabilityIni.GetFloat(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.RadianceCache.MinRoughness"), EpicMinRough)
			&& EpicMinRough >= MinSafeRadianceCacheMinRoughness
			&& FMath::IsNearlyEqual(EpicMinRough, ExpectedEpicRadianceCacheMinRough, 1.e-4f));
		TestTrue(TEXT("P1.2-A1/V30-W2: ReflectionQuality@3 RadianceCache.MaxRoughness == 0.38"),
			ScalabilityIni.GetFloat(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.RadianceCache.MaxRoughness"), EpicMaxRough)
			&& FMath::IsNearlyEqual(EpicMaxRough, ExpectedEpicRadianceCacheMaxRough, 1.e-4f));
		TestTrue(TEXT("P1.2-A1/P2.3A: ReflectionQuality@3 RadianceCache.MinTraceDistance == 200"),
			ScalabilityIni.GetFloat(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.RadianceCache.MinTraceDistance"), EpicMinDist)
			&& FMath::IsNearlyEqual(EpicMinDist, ExpectedEpicRadianceCacheMinDistCm, 1.e-3f));
		TestTrue(TEXT("P1.2-A1/P2.3A: ReflectionQuality@3 RadianceCache.MaxTraceDistance == 800"),
			ScalabilityIni.GetFloat(TEXT("ReflectionQuality@3"), TEXT("r.Lumen.Reflections.RadianceCache.MaxTraceDistance"), EpicMaxDist)
			&& FMath::IsNearlyEqual(EpicMaxDist, ExpectedEpicRadianceCacheMaxDistCm, 1.e-3f));

		float EpicLocalBias = -1.f, EpicLocalMovBias = -1.f, CineLocalBias = -1.f, CineLocalMovBias = -1.f;
		TestTrue(TEXT("P1.2-A1/D1: ShadowQuality@3 ResolutionLodBiasLocal == 2.0"),
			ScalabilityIni.GetFloat(TEXT("ShadowQuality@3"), TEXT("r.Shadow.Virtual.ResolutionLodBiasLocal"), EpicLocalBias)
			&& FMath::IsNearlyEqual(EpicLocalBias, ExpectedEpicVsmLocalLodBias, 1.e-4f));
		TestTrue(TEXT("P1.2-A1/D1: ShadowQuality@3 ResolutionLodBiasLocalMoving == 2.0"),
			ScalabilityIni.GetFloat(TEXT("ShadowQuality@3"), TEXT("r.Shadow.Virtual.ResolutionLodBiasLocalMoving"), EpicLocalMovBias)
			&& FMath::IsNearlyEqual(EpicLocalMovBias, ExpectedEpicVsmLocalMovingLodBias, 1.e-4f));
		TestTrue(TEXT("P1.2-A1/D1: ShadowQuality@Cine preserves ResolutionLodBiasLocal == 0.0"),
			ScalabilityIni.GetFloat(TEXT("ShadowQuality@Cine"), TEXT("r.Shadow.Virtual.ResolutionLodBiasLocal"), CineLocalBias)
			&& FMath::IsNearlyEqual(CineLocalBias, ExpectedCineVsmLocalLodBias, 1.e-4f));
		TestTrue(TEXT("P1.2-A1/D1: ShadowQuality@Cine preserves ResolutionLodBiasLocalMoving == 0.0"),
			ScalabilityIni.GetFloat(TEXT("ShadowQuality@Cine"), TEXT("r.Shadow.Virtual.ResolutionLodBiasLocalMoving"), CineLocalMovBias)
			&& FMath::IsNearlyEqual(CineLocalMovBias, ExpectedCineVsmLocalMovingLodBias, 1.e-4f));

		// Ultra (@Cine) preserves uncompromised hero defaults.
		int32 CineBilat = 0, CineForceOpaque = -1, CineShadowTrans = -1, CineHiZIter = 0, CineHiZOcc = -1, CineRadCache = -1;
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@Cine preserves BilateralFilter.NumSamples == 4"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.Reflections.BilateralFilter.NumSamples"), CineBilat)
			&& CineBilat == ExpectedCineBilateralNumSamples);
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@Cine preserves HitLighting.ForceOpaque == 0"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.HardwareRayTracing.HitLighting.ForceOpaque"), CineForceOpaque)
			&& CineForceOpaque == ExpectedCineHitLightingForceOpaque);
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@Cine preserves HitLighting.ShadowTranslucencyMode == 1"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.HardwareRayTracing.HitLighting.ShadowTranslucencyMode"), CineShadowTrans)
			&& CineShadowTrans == ExpectedCineShadowTranslucencyMode);
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@Cine preserves HierarchicalScreenTraces.MaxIterations == 50"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.Reflections.HierarchicalScreenTraces.MaxIterations"), CineHiZIter)
			&& CineHiZIter == ExpectedCineHiZMaxIterations);
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@Cine preserves HierarchicalScreenTraces.MinimumOccupancy == 0"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.Reflections.HierarchicalScreenTraces.MinimumOccupancy"), CineHiZOcc)
			&& CineHiZOcc == ExpectedCineHiZMinOccupancy);
		TestTrue(TEXT("P1.2-A1: ReflectionQuality@Cine preserves RadianceCache == 0"),
			ScalabilityIni.GetInt(TEXT("ReflectionQuality@Cine"), TEXT("r.Lumen.Reflections.RadianceCache"), CineRadCache)
			&& CineRadCache == ExpectedCineRadianceCacheEnable);
	}

	// =========================================================================
	// 2. P1.2-B1: UTourVfxQuadMeshComponent Unlit compact zero-tangent-lock path
	// =========================================================================
	{
		TestTrue(TEXT("P1.2-B1: DefaultUnlitCompactVertexUpdate == true"),
			TourVfxQuadMeshConstants::DefaultUnlitCompactVertexUpdate);
		TestEqual(TEXT("P1.2-B1: VerticesPerQuad == 4"),
			TourVfxQuadMeshConstants::VerticesPerQuad, 4);
		TestEqual(TEXT("P1.2-B1: IndicesPerQuad == 6"),
			TourVfxQuadMeshConstants::IndicesPerQuad, 6);
		TestEqual(TEXT("P1.2-B1: TrianglesPerQuad == 2"),
			TourVfxQuadMeshConstants::TrianglesPerQuad, 2);

		UTourVfxQuadMeshComponent* VfxComp = NewObject<UTourVfxQuadMeshComponent>(GetTransientPackage());
		if (TestNotNull(TEXT("P1.2-B1: Transient UTourVfxQuadMeshComponent constructed"), VfxComp))
		{
			TestTrue(TEXT("P1.2-B1: bUnlitCompactVertexUpdate defaults to true"),
				VfxComp->IsUnlitCompactVertexUpdate());

			const int32 TotalVerts = TestTotalVfxQuads * TourVfxQuadMeshConstants::VerticesPerQuad;
			TArray<FVector> Verts;
			TArray<int32> Indices;
			TArray<FVector> Normals;
			TArray<FVector2D> UV0, UV1;
			TArray<FLinearColor> Colors;
			Verts.SetNum(TotalVerts);
			Normals.Init(FVector::UpVector, TotalVerts);
			UV0.Init(FVector2D::ZeroVector, TotalVerts);
			UV1.Init(FVector2D::ZeroVector, TotalVerts);
			Colors.Init(FLinearColor::White, TotalVerts);
			Indices.Reserve(TestTotalVfxQuads * TourVfxQuadMeshConstants::IndicesPerQuad);

			for (int32 Q = 0; Q < TestTotalVfxQuads; ++Q)
			{
				const int32 BaseV = Q * TourVfxQuadMeshConstants::VerticesPerQuad;
				const double Cx = double(Q) * TestQuadSpacingCm;
				Verts[BaseV + 0] = FVector(Cx - TestQuadHalfSizeCm, -TestQuadHalfSizeCm, 0.0);
				Verts[BaseV + 1] = FVector(Cx + TestQuadHalfSizeCm, -TestQuadHalfSizeCm, 0.0);
				Verts[BaseV + 2] = FVector(Cx + TestQuadHalfSizeCm,  TestQuadHalfSizeCm, 0.0);
				Verts[BaseV + 3] = FVector(Cx - TestQuadHalfSizeCm,  TestQuadHalfSizeCm, 0.0);
				Indices.Append({ BaseV + 0, BaseV + 1, BaseV + 2, BaseV + 0, BaseV + 2, BaseV + 3 });
			}

			VfxComp->CreateMeshSection_LinearColor(0, Verts, Indices, Normals, UV0, UV1, Colors, true);

			// Collapse trailing quads [TestAutoActiveVfxQuads .. TestTotalVfxQuads) -> auto active prefix detection.
			for (int32 Q = TestAutoActiveVfxQuads; Q < TestTotalVfxQuads; ++Q)
			{
				const int32 BaseV = Q * TourVfxQuadMeshConstants::VerticesPerQuad;
				const FVector CollapsePos(10.0, 20.0, 0.0);
				Verts[BaseV + 0] = CollapsePos;
				Verts[BaseV + 1] = CollapsePos;
				Verts[BaseV + 2] = CollapsePos;
				Verts[BaseV + 3] = CollapsePos;
				Colors[BaseV + 0].A = 0.0f;
				Colors[BaseV + 1].A = 0.0f;
				Colors[BaseV + 2].A = 0.0f;
				Colors[BaseV + 3].A = 0.0f;
			}

			TestEqual(TEXT("P1.2-B1: ResolveActiveQuadCount trims collapsed tail quads to 5"),
				UTourVfxQuadMeshComponent::ResolveActiveQuadCount(Verts, INDEX_NONE), TestAutoActiveVfxQuads);

			VfxComp->ResetUpdateStats();
			VfxComp->UpdateMeshSection_LinearColor(0, Verts, Normals, UV0, UV1, Colors, true);
			const FTourVfxQuadUpdateStats AutoStats = VfxComp->GetLastUpdateStats();
			TestEqual(TEXT("P1.2-B1: Compact auto update locks 0 tangent buffers"), AutoStats.TangentBufferLockCount, uint64(0));
			TestEqual(TEXT("P1.2-B1: Compact auto update locks 1 position buffer"), AutoStats.PositionBufferLockCount, uint64(1));
			TestEqual(TEXT("P1.2-B1: Compact auto update uploads only ActiveQuadCount * 4 vertices"),
				AutoStats.LastUploadedVertexCount, TestAutoActiveVfxQuads * TourVfxQuadMeshConstants::VerticesPerQuad);
			TestEqual(TEXT("P1.2-B1: Compact auto update records LastActiveQuadCount == 5"),
				AutoStats.LastActiveQuadCount, TestAutoActiveVfxQuads);

			// Explicit ActiveQuadCount hint uploads exactly ActiveQuadCount * 4 vertices with 0 tangent locks.
			VfxComp->UpdateMeshSection_LinearColor(0, Verts, Normals, UV0, UV1, Colors, true, TestExplicitActiveVfxQuads);
			const FTourVfxQuadUpdateStats ExplicitStats = VfxComp->GetLastUpdateStats();
			TestEqual(TEXT("P1.2-B1: Explicit ActiveQuadCount compact update locks 0 tangent buffers"),
				ExplicitStats.TangentBufferLockCount, uint64(0));
			TestEqual(TEXT("P1.2-B1: Explicit ActiveQuadCount uploads exactly 3 * 4 = 12 vertices"),
				ExplicitStats.LastUploadedVertexCount, TestExplicitActiveVfxQuads * TourVfxQuadMeshConstants::VerticesPerQuad);

			// Disabling bUnlitCompactVertexUpdate restores legacy full-buffer + tangent upload path.
			VfxComp->SetUnlitCompactVertexUpdate(false);
			VfxComp->UpdateMeshSection_LinearColor(0, Verts, Normals, UV0, UV1, Colors, true);
			const FTourVfxQuadUpdateStats FullStats = VfxComp->GetLastUpdateStats();
			TestEqual(TEXT("P1.2-B1: Full lit update locks tangent buffer once"), FullStats.TangentBufferLockCount, uint64(1));
			TestEqual(TEXT("P1.2-B1: Full lit update uploads all 64 vertices"), FullStats.LastUploadedVertexCount, TotalVerts);
		}
	}

	// =========================================================================
	// 3. P1.2-B3: TourTrackWetness WillStepOnDelta + Single-Flight Async PDE Byte-Exact Parity
	// =========================================================================
	{
		const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey =
			TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::SilverstoneGP);

		TourWetness::FTourTrackWetnessSim SimSync;
		TourWetness::FTourTrackWetnessSim SimAsync;
		SimSync.Initialize(TourTrackRegistry::ETourCircuitId::SilverstoneGP, *Survey, GetTransientPackage());
		SimAsync.Initialize(TourTrackRegistry::ETourCircuitId::SilverstoneGP, *Survey, GetTransientPackage());

		// Dry fast-path & WillStepOnDelta gating checks.
		TourWetness::FWeatherEnvState DryEnv;
		DryEnv.bWetActive = 0;
		DryEnv.RainRateMmPerHr = 0.0f;
		TestFalse(TEXT("P1.2-B3: WillStepOnDelta(0.05s, DryEnv) == false when bone-dry"),
			SimAsync.WillStepOnDelta(TestStepTriggerDeltaS, DryEnv));
		TestFalse(TEXT("P1.2-B3: WillStepOnDelta(0.012s) == false before 50 ms threshold"),
			SimAsync.WillStepOnDelta(TestSubStepDeltaS));
		TestTrue(TEXT("P1.2-B3: WillStepOnDelta(0.05s) == true at 50 ms threshold"),
			SimAsync.WillStepOnDelta(TestStepTriggerDeltaS));

		TourWetness::FWeatherEnvState RainEnv;
		RainEnv.bWetActive = 1;
		RainEnv.RainRateMmPerHr = TestRainRateMmPerHr;
		RainEnv.RelativeHumidity = 0.90f;
		RainEnv.DryTrackTempC = 17.0f;
		RainEnv.WaterTempC = 14.0f;
		RainEnv.WindSpeedMps = 4.5f;
		RainEnv.SolarIrradiance = 0.25f;

		SimSync.SeedRealisticRainWetness(TestSeedWetness01, TestSeedBaseDepthMm, TestSeedBasinFillFrac, TestSeedOrganicAmpMm, RainEnv);
		SimAsync.SeedRealisticRainWetness(TestSeedWetness01, TestSeedBaseDepthMm, TestSeedBasinFillFrac, TestSeedOrganicAmpMm, RainEnv);

		const double TrackLenM = SimSync.GetTrackLengthM();
		const double HalfWM = SimSync.GetNominalHalfWidthM();
		TArray<TourWetness::FWheelTrackPass> Passes;
		Passes.Reserve(TestWetnessWheelCarCount * 4);

		for (int32 Step = 0; Step < TestAsyncPdeStepCount; ++Step)
		{
			RainEnv.SimTimeS = float(Step) * TourWetness::FTourTrackWetnessSim::FixedStepS;
			Passes.Reset();
			for (int32 CarIdx = 0; CarIdx < TestWetnessWheelCarCount; ++CarIdx)
			{
				const double BaseSt = FMath::Fmod(120.0 + double(CarIdx) * 35.0 + double(Step) * TestWheelSpeedMps * double(TourWetness::FTourTrackWetnessSim::FixedStepS), TrackLenM);
				const double PrevSt = FMath::Fmod(BaseSt - TestWheelSpeedMps * double(TourWetness::FTourTrackWetnessSim::FixedStepS) + TrackLenM, TrackLenM);
				const double CarLat = -2.2 + double(CarIdx) * 1.4;
				for (int32 W = 0; W < 4; ++W)
				{
					TourWetness::FWheelTrackPass P;
					P.CarId = static_cast<uint16>(CarIdx);
					P.PrevStationM = PrevSt;
					P.CurStationM = BaseSt;
					P.PrevLateralM = CarLat + ((W % 2 == 0) ? -0.85 : 0.85);
					P.CurLateralM = P.PrevLateralM;
					P.HalfWidthM = HalfWM;
					P.SpeedMps = TestWheelSpeedMps;
					P.LoadN = TestWheelLoadN;
					P.TireWidthM = TestWheelWidthM;
					P.TreadDepthMm = TestWheelTreadDepthMm;
					P.VoidFraction = TestWheelVoidFrac;
					P.TreadTempC = TestWheelTreadTempC;
					P.bSupported = 1u;
					Passes.Add(P);
				}
			}

			SimSync.StepFixed20Hz(RainEnv, Passes);
			TestTrue(TEXT("P1.2-B3: TryBeginAsyncStepFixed20Hz launches single-flight worker"),
				SimAsync.TryBeginAsyncStepFixed20Hz(RainEnv, Passes));
			TestTrue(TEXT("P1.2-B3: HarvestAsyncStep(true) commits completed async step"),
				SimAsync.HarvestAsyncStep(/*bBlockUntilComplete=*/true));
			TestFalse(TEXT("P1.2-B3: IsAsyncStepInFlight == false after harvest"),
				SimAsync.IsAsyncStepInFlight());
		}

		TestEqual(TEXT("P1.2-B3: AsyncStepCount == TestAsyncPdeStepCount"),
			SimAsync.GetAsyncStepCount(), uint64(TestAsyncPdeStepCount));
		TestEqual(TEXT("P1.2-B3: Generation parity between sync and async PDE"),
			SimAsync.GetGeneration(), SimSync.GetGeneration());
		TestEqual(TEXT("P1.2-B3: GpuUploadCount parity between sync and async PDE"),
			SimAsync.GetGpuUploadCount(), SimSync.GetGpuUploadCount());
		TestEqual(TEXT("P1.2-B3: GpuUploadBytes parity between sync and async PDE"),
			SimAsync.GetGpuUploadBytes(), SimSync.GetGpuUploadBytes());
		TestEqual(TEXT("P1.2-B3: MeanSurfaceWetness bit-exact parity"),
			SimAsync.GetMeanSurfaceWetness(), SimSync.GetMeanSurfaceWetness());
		TestEqual(TEXT("P1.2-B3: MeanWaterDepthMm bit-exact parity"),
			SimAsync.GetMeanWaterDepthMm(), SimSync.GetMeanWaterDepthMm());
		TestEqual(TEXT("P1.2-B3: PeakWaterDepthMm bit-exact parity"),
			SimAsync.GetPeakWaterDepthMm(), SimSync.GetPeakWaterDepthMm());

		const TSharedPtr<const TourWetness::FTourWetnessSnapshot> SnapSync = SimSync.GetSnapshot();
		const TSharedPtr<const TourWetness::FTourWetnessSnapshot> SnapAsync = SimAsync.GetSnapshot();
		if (TestTrue(TEXT("P1.2-B3: Both sync and async snapshots valid"), SnapSync.IsValid() && SnapAsync.IsValid()))
		{
			TestEqual(TEXT("P1.2-B3: Snapshot RGBA8 count matches GridTexelCount"),
				SnapAsync->PackedRGBA8.Num(), TourWetness::GridTexelCount);
			const int32 SnapCmp = FMemory::Memcmp(
				SnapSync->PackedRGBA8.GetData(),
				SnapAsync->PackedRGBA8.GetData(),
				sizeof(FColor) * TourWetness::GridTexelCount);
			TestEqual(TEXT("P1.2-B3: 512 KB Snapshot PackedRGBA8 is 100% byte-exact vs sync StepFixed20Hz"), SnapCmp, 0);
		}

		const TArrayView<const FColor> GpuSync = SimSync.GetLastUploadedGpuBufferView();
		const TArrayView<const FColor> GpuAsync = SimAsync.GetLastUploadedGpuBufferView();
		if (TestEqual(TEXT("P1.2-B3: Transposed GPU buffer length matches"), GpuAsync.Num(), GpuSync.Num())
			&& GpuSync.Num() == TourWetness::GridTexelCount)
		{
			const int32 GpuCmp = FMemory::Memcmp(
				GpuSync.GetData(),
				GpuAsync.GetData(),
				sizeof(FColor) * TourWetness::GridTexelCount);
			TestEqual(TEXT("P1.2-B3: 512 KB 16x16 tiled transposed GPU buffer is 100% byte-exact vs sync"), GpuCmp, 0);
		}
	}

	// =========================================================================
	// 4. P1.2-C: Single-Element FShapedGlyphSequence HUD 0.000 px Parity & <= 1/4 Element Count
	// =========================================================================
	{
		TestEqual(TEXT("P1.2-C: Named constant ShapedSeqCacheSlotCount == 128"),
			TourUI::TourHudFontConstants::ShapedSeqCacheSlotCount, ExpectedShapedSeqCacheSlots);
		TestEqual(TEXT("P1.2-C: Named constant ShapedRunCacheSlotCount == 64"),
			TourUI::TourHudFontConstants::ShapedRunCacheSlotCount, ExpectedShapedRunCacheSlots);

		const bool bHasSlate = FSlateApplication::IsInitialized() && FSlateApplication::Get().GetRenderer() != nullptr;
		if (TestTrue(TEXT("P1.2-C: Slate renderer & FontCache available"), bHasSlate))
		{
			const TSharedRef<FSlateFontMeasure> MeasureRef = FSlateApplication::Get().GetRenderer()->GetFontMeasureService();
			const TSharedRef<FSlateFontCache> FontCacheRef = FSlateApplication::Get().GetRenderer()->GetFontCache();
			TourUI::FHudFontMetricsCache& Cache = TourUI::FHudFontMetricsCache::Get();
			Cache.Reset();

			const ETourLanguage OrigLang = TourLoc::GetLanguage();
			const float TestScales[] = { 1.0f, 1.2f, 2.4f }; // 900p, 1080p, 4K DPI scales
			const TCHAR* TabularCases[] = {
				TEXT("1:28.456"),
				TEXT("00:00.000"),
				TEXT("+12.849"),
				TEXT("P8  284 KM/H"),
				TEXT("100%"),
				TEXT("LAP 3 / 5")
			};

			for (const ETourLanguage Lang : { ETourLanguage::English, ETourLanguage::SimplifiedChinese })
			{
				TourLoc::SetLanguage(Lang);
				for (const float FontScale : TestScales)
				{
					for (const TCHAR* CaseText : TabularCases)
					{
						const FString Str(CaseText);
						TourUI::FHudFontMetricsEntry* Entry = nullptr;
						bool bHasDigit = false;
						float TotalW = 0.f;
						FVector2D WholeExt = FVector2D::ZeroVector;
						TArray<TourUI::FHudNonDigitRun, TInlineAllocator<TourUI::TourHudFontConstants::InlineRunCapacity>> Runs;

						TourUI::FHudFontMetricsCache::EvaluateHudTextLayout(
							*MeasureRef, Str, 20.f, FName(TEXT("Bold")), true, 0.f, 9.f,
							Entry, bHasDigit, TotalW, WholeExt, Runs);
						if (!TestNotNull(TEXT("P1.2-C: Valid font metrics entry"), Entry))
						{
							continue;
						}

						const int32 LegacyElements = TourUI::FHudFontMetricsCache::ComputeLegacyHudTextElementCount(
							bHasDigit, Str, MakeArrayView(Runs));
						TestTrue(FString::Printf(TEXT("P1.2-C: '%s' legacy element count (%d) >= 4 -> single MakeShapedText is <= 1/4"),
							CaseText, LegacyElements), LegacyElements >= MinElementReductionRatio);

						bool bCacheHitFirst = true;
						const FShapedGlyphSequencePtr Seq = TourUI::FHudFontMetricsCache::GetOrBuildHudShapedSequence(
							*FontCacheRef, *Entry, FontScale, Str, bHasDigit, MakeArrayView(Runs), &bCacheHitFirst);
						if (!TestTrue(FString::Printf(TEXT("P1.2-C: Built single FShapedGlyphSequence for '%s' (scale=%.1f)"),
							CaseText, FontScale), Seq.IsValid() && Seq->GetGlyphsToRender().Num() > 0))
						{
							continue;
						}
						TestFalse(TEXT("P1.2-C: First build is a cache miss"), bCacheHitFirst);

						// Verify 0.000 px coordinate parity for every digit & non-digit run against legacy HudText() math.
						TourUI::FHudShapedScaleCache& SC = TourUI::FHudFontMetricsCache::FindOrBuildShapedScaleCache(
							*FontCacheRef, *Entry, FontScale);
						const TArray<FShapedGlyphEntry>& Glyphs = Seq->GetGlyphsToRender();

						int32 GlyphCursor = 0;
						int32 LineXPx = 0;
						float RelX = 0.0f;
						int32 RunIdx = 0;
						int32 RunStart = -1;
						const int32 Len = Str.Len();

						for (int32 I = 0; I <= Len; ++I)
						{
							const bool bIsDigit = (I < Len) && (Str[I] >= TEXT('0') && Str[I] <= TEXT('9'));
							if (I == Len || bIsDigit)
							{
								if (RunStart >= 0)
								{
									const TourUI::FHudNonDigitRun& R = Runs[RunIdx++];
									const float LeadW = float(R.LeadSpaces) * Entry->SpaceW;
									RelX += LeadW;
									if (R.CoreLen > 0)
									{
										const int32 ExpectedRunStartPx = FMath::RoundToInt(RelX * FontScale);
										if (TestTrue(TEXT("P1.2-C: Run has shaped glyph"), GlyphCursor < Glyphs.Num()))
										{
											// Advance past all glyphs belonging to this run [R.CoreStart, R.CoreStart + R.CoreLen).
											const int32 RunEndIdx = R.CoreStart + R.CoreLen;
											bool bCheckedFirst = false;
											while (GlyphCursor < Glyphs.Num() && Glyphs[GlyphCursor].SourceIndex >= R.CoreStart && Glyphs[GlyphCursor].SourceIndex < RunEndIdx)
											{
												const FShapedGlyphEntry& G = Glyphs[GlyphCursor];
												if (!bCheckedFirst && R.CoreLen == 1)
												{
													FShapedGlyphEntry Tmpl;
													if (TourUI::FHudFontMetricsCache::TryGetAsciiGlyphTemplate(*FontCacheRef, Entry->Font, SC, Str[R.CoreStart], Tmpl))
													{
														const int32 ActualStartPx = LineXPx + int32(G.XOffset) - int32(Tmpl.XOffset);
														TestTrue(FString::Printf(TEXT("P1.2-C: 0.000 px parity for run char '%c' in '%s'"), Str[R.CoreStart], CaseText),
															FMath::Abs(float(ActualStartPx - ExpectedRunStartPx)) <= ExactCoordParityTolerancePx);
													}
												}
												bCheckedFirst = true;
												LineXPx += int32(G.XAdvance);
												++GlyphCursor;
											}
										}
									}
									RelX += (R.RunWidth - LeadW);
									RunStart = -1;
								}
								if (bIsDigit)
								{
									const int32 DigitIdx = int32(Str[I] - TEXT('0'));
									const int32 ExpectedDigitPx = FMath::RoundToInt((RelX + Entry->DigitPadX[DigitIdx]) * FontScale);
									if (TestTrue(TEXT("P1.2-C: Digit has shaped glyph"), GlyphCursor < Glyphs.Num()))
									{
										const FShapedGlyphEntry& G = Glyphs[GlyphCursor];
										const int32 ActualDigitPx = LineXPx + int32(G.XOffset) - int32(SC.DigitGlyphs[DigitIdx].XOffset);
										TestTrue(FString::Printf(TEXT("P1.2-C: 0.000 px parity for digit '%c' in '%s' (scale=%.1f)"),
											Str[I], CaseText, FontScale),
											FMath::Abs(float(ActualDigitPx - ExpectedDigitPx)) <= ExactCoordParityTolerancePx);
										LineXPx += int32(G.XAdvance);
										++GlyphCursor;
									}
									RelX += Entry->MaxDigitW;
								}
							}
							else if (RunStart < 0)
							{
								RunStart = I;
							}
						}

						TestEqual(TEXT("P1.2-C: Consumed exact glyph count"), GlyphCursor, Glyphs.Num());

						// Second lookup must hit the 128-slot direct-mapped cache with zero reshaping.
						bool bCacheHitSecond = false;
						const FShapedGlyphSequencePtr Seq2 = TourUI::FHudFontMetricsCache::GetOrBuildHudShapedSequence(
							*FontCacheRef, *Entry, FontScale, Str, bHasDigit, MakeArrayView(Runs), &bCacheHitSecond);
						TestTrue(TEXT("P1.2-C: Repeated string hits 128-slot shaped text cache"), bCacheHitSecond && Seq2 == Seq);
					}
				}
			}

			TourLoc::SetLanguage(OrigLang);
		}

		// Verify source contract: HudText uses MakeShapedText & always-on racing HUD panels pruned redundant FScopedClip.
		FString InternalSrc;
		TestTrue(TEXT("P1.2-C: Read TourDisplayInternal.h"),
			FFileHelper::LoadFileToString(InternalSrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/HUD/TourDisplayInternal.h"))));
		TestTrue(TEXT("P1.2-C: TourDisplayInternal.h emits FSlateDrawElement::MakeShapedText"),
			InternalSrc.Contains(TEXT("FSlateDrawElement::MakeShapedText")));

		const TCHAR* PrunedHudFiles[] = {
			TEXT("Source/UnrealTour/HUD/TourDisplayInstruments.cpp"),
			TEXT("Source/UnrealTour/HUD/TourDisplayMinimap.cpp"),
			TEXT("Source/UnrealTour/HUD/TourDisplayPerfOverlay.cpp"),
			TEXT("Source/UnrealTour/HUD/TourDisplayRaceOrder.cpp"),
			TEXT("Source/UnrealTour/HUD/TourDisplayStartLights.cpp"),
		};
		for (const TCHAR* RelPath : PrunedHudFiles)
		{
			FString Src;
			if (TestTrue(FString::Printf(TEXT("P1.2-C: Read %s"), RelPath),
				FFileHelper::LoadFileToString(Src, *(FPaths::ProjectDir() / RelPath))))
			{
				TArray<FString> Lines;
				Src.ParseIntoArrayLines(Lines, false);
				bool bHasActiveScopedClip = false;
				for (const FString& L : Lines)
				{
					const int32 Cmt = L.Find(TEXT("//"));
					const FString Code = (Cmt != INDEX_NONE) ? L.Left(Cmt) : L;
					if (Code.Contains(TEXT("FScopedClip")))
					{
						bHasActiveScopedClip = true;
						break;
					}
				}
				TestFalse(FString::Printf(TEXT("P1.2-C: %s pruned redundant FScopedClip scopes"), RelPath),
					bHasActiveScopedClip);
			}
		}
	}

	// =========================================================================
	// 5. P1.2-D1: Menu Prewarmer Uncooked Single-Threaded Throttling Constants & Deferral
	// =========================================================================
	{
		TestEqual(TEXT("P1.2-D1: UncookedPrewarmAsyncBatchSize == 1"),
			FTourMenuPrewarmer::UncookedPrewarmAsyncBatchSize, ExpectedUncookedBatchSize);
		TestEqual(TEXT("P1.2-D1: UncookedPrewarmMaxInFlightBatches == 1"),
			FTourMenuPrewarmer::UncookedPrewarmMaxInFlightBatches, ExpectedUncookedMaxInFlight);
		TestTrue(TEXT("P1.2-D1: UncookedPrewarmStartDelaySec == 10.0 s"),
			FMath::IsNearlyEqual(FTourMenuPrewarmer::UncookedPrewarmStartDelaySec, ExpectedUncookedStartDelaySec, 1.e-6));
		TestEqual(TEXT("P1.2-D1: UncookedPrewarmPostLoadCooldownFrames == 2"),
			FTourMenuPrewarmer::UncookedPrewarmPostLoadCooldownFrames, ExpectedUncookedCooldownFrames);
		TestTrue(TEXT("P1.2-D1: UncookedPrewarmFrameDtGuardSec == 0.016 s"),
			FMath::IsNearlyEqual(FTourMenuPrewarmer::UncookedPrewarmFrameDtGuardSec, ExpectedUncookedDtGuardSec, 1.e-6f));
		TestTrue(TEXT("P1.2-D1: UncookedAsyncLoadingTimeLimitMs == 1.5 ms"),
			FMath::IsNearlyEqual(FTourMenuPrewarmer::UncookedAsyncLoadingTimeLimitMs, ExpectedUncookedTimeLimitMs, 1.e-6f));

		const FTourMenuPrewarmer::FEffectiveThrottleConfig CookedCfg =
			FTourMenuPrewarmer::ResolveThrottleConfig(/*bMultithreadedAsyncLoading=*/true);
		TestEqual(TEXT("P1.2-D1: Cooked config keeps 8x2 batching"), CookedCfg.BatchSize, FTourMenuPrewarmer::PrewarmAsyncBatchSize);
		TestEqual(TEXT("P1.2-D1: Cooked config keeps 2 in-flight batches"), CookedCfg.MaxInFlightBatches, FTourMenuPrewarmer::PrewarmMaxInFlightBatches);
		TestEqual(TEXT("P1.2-D1: Cooked config has 0 cooldown frames"), CookedCfg.PostLoadCooldownFrames, 0);
		TestFalse(TEXT("P1.2-D1: Cooked config disables single-threaded throttle"), CookedCfg.bSingleThreadedThrottle);

		const FTourMenuPrewarmer::FEffectiveThrottleConfig UncookedCfg =
			FTourMenuPrewarmer::ResolveThrottleConfig(/*bMultithreadedAsyncLoading=*/false);
		TestEqual(TEXT("P1.2-D1: Uncooked config throttles to 1 asset/batch"), UncookedCfg.BatchSize, ExpectedUncookedBatchSize);
		TestEqual(TEXT("P1.2-D1: Uncooked config throttles to 1 in-flight batch"), UncookedCfg.MaxInFlightBatches, ExpectedUncookedMaxInFlight);
		TestTrue(TEXT("P1.2-D1: Uncooked config defers start to 10.0 s"),
			FMath::IsNearlyEqual(UncookedCfg.StartDelaySec, ExpectedUncookedStartDelaySec, 1.e-6));
		TestEqual(TEXT("P1.2-D1: Uncooked config uses 2-frame post-load cooldown"), UncookedCfg.PostLoadCooldownFrames, ExpectedUncookedCooldownFrames);
		TestTrue(TEXT("P1.2-D1: Uncooked config enables single-threaded throttle"), UncookedCfg.bSingleThreadedThrottle);

		// Runtime check: in uncooked single-threaded editor/cmd mode, opening clock < 0.35 s submits 0 async batches.
		if (!IsAsyncLoadingMultithreaded())
		{
			FTourMenuPrewarmer Prewarmer;
			TourMenu::FMenuState Menu;
			Menu.Clock = TestMenuOpeningClockSec;
			TourSettings::FTourSettings Settings;
			TourSettings::ResetToDefaults(Settings);

			Prewarmer.Tick(Menu, Settings, TestMenuNominalDtSec);
			Prewarmer.Tick(Menu, Settings, TestMenuNominalDtSec);
			TestEqual(TEXT("P1.2-D1: Uncooked opening window (< 10.0 s) submits 0 GT async-load batches"),
				Prewarmer.GetAsyncBatchSubmitCount(), 0);
			Prewarmer.Reset();
		}
	}

	// =========================================================================
	// 6. P1.2-B2 (Wave 2): CarBody & WeatherSubsystem MID Dirty-Checking + 1-DC Zero-RT Rival Halo Batching
	// =========================================================================
	{
		TestTrue(TEXT("P1.2-B2: ATourCarBody::HaloIntensityDirtyEps == 0.005"),
			FMath::IsNearlyEqual(ATourCarBody::HaloIntensityDirtyEps, 0.005f, 1.e-5f));
		TestTrue(TEXT("P1.2-B2: TourWeather::Constants::RainLensParamDirtyEps == 0.002"),
			FMath::IsNearlyEqual(TourWeather::Constants::RainLensParamDirtyEps, 0.002f, 1.e-5f));

		// 6a. Standalone rival ATourCarBody uses zero-RT UTourVfxQuadMeshComponent and skips steady-state HaloMID writes.
		ATourCarBody* RivalBody = NewObject<ATourCarBody>(GetTransientPackage());
		if (TestNotNull(TEXT("P1.2-B2: Transient rival ATourCarBody constructed"), RivalBody))
		{
			RivalBody->SetWeatherLightingState(1, false, 1.0f, 2.6f, false, -1.0f, 45.0f, false, 0.0f, false, 0.0f, 0.0f, false);
			TestTrue(TEXT("P1.2-B2: Standalone rival halos visible"), RivalBody->AreHeadlightHalosVisible());
			const UTourVfxQuadMeshComponent* HaloMesh = RivalBody->GetHeadlightHaloMeshComponent();
			if (TestNotNull(TEXT("P1.2-B2: HeadlightHaloMesh migrated to UTourVfxQuadMeshComponent"), HaloMesh))
			{
				TestFalse(TEXT("P1.2-B2: HeadlightHaloMesh IsRayTracingRelevant() == false"), HaloMesh->IsRayTracingRelevant());
			}
			const uint64 WritesAfterInit = RivalBody->GetHaloMidParamWriteCount();
			for (int32 Frame = 0; Frame < 10; ++Frame)
			{
				RivalBody->SetWeatherLightingState(1, false, 1.0f, 2.6f, false, -1.0f, 45.0f, false, 0.0f, false, 0.0f, 0.0f, false);
			}
			TestEqual(TEXT("P1.2-B2: 10 steady-state frames emit 0 redundant HeadlightHaloMID writes"),
				RivalBody->GetHaloMidParamWriteCount(), WritesAfterInit);
		}

		// 6b. External batched rival halo mode suppresses per-car mesh creation while preserving AreHeadlightHalosVisible().
		ATourCarBody* BatchedRivalBody = NewObject<ATourCarBody>(GetTransientPackage());
		if (TestNotNull(TEXT("P1.2-B2: Transient batched rival ATourCarBody constructed"), BatchedRivalBody))
		{
			BatchedRivalBody->SetWeatherLightingState(2, false, 1.0f, 2.6f, false, -1.0f, 45.0f, false, 0.0f, false, 0.0f, 0.0f, true);
			TestTrue(TEXT("P1.2-B2: Batched rival reports AreHeadlightHalosVisible() == true"), BatchedRivalBody->AreHeadlightHalosVisible());
			TestTrue(TEXT("P1.2-B2: Batched rival sets IsUsingExternalBatchedHalos() == true"), BatchedRivalBody->IsUsingExternalBatchedHalos());
			TestNull(TEXT("P1.2-B2: Batched rival spawns 0 per-car HeadlightHaloMesh components"), BatchedRivalBody->GetHeadlightHaloMeshComponent());
		}

		// 6c. ATourRainVolumeActor batches 7 rivals into 1 zero-RT UTourVfxQuadMeshComponent draw call with MID dirty-check.
		ATourRainVolumeActor* RainActor = NewObject<ATourRainVolumeActor>(GetTransientPackage());
		if (TestNotNull(TEXT("P1.2-B2: Transient ATourRainVolumeActor constructed"), RainActor))
		{
			const UTourVfxQuadMeshComponent* BatchMesh = RainActor->GetRivalHaloBatchMeshComponent();
			if (TestNotNull(TEXT("P1.2-B2: RivalHaloBatchMesh exists on ATourRainVolumeActor"), BatchMesh))
			{
				TestFalse(TEXT("P1.2-B2: RivalHaloBatchMesh IsRayTracingRelevant() == false"), BatchMesh->IsRayTracingRelevant());
			}
			TArray<ATourRainVolumeActor::FRivalHaloInstance> Rivals;
			for (int32 I = 0; I < 7; ++I)
			{
				ATourRainVolumeActor::FRivalHaloInstance Inst;
				Inst.WorldTransform = FTransform(FRotator::ZeroRotator, FVector(double(I) * 800.0, 0.0, 50.0));
				Inst.HeadlightLocalOffsetCm = FVector(215.0, 70.0, 20.0);
				Rivals.Add(Inst);
			}
			RainActor->UpdateBatchedRivalHalos(Rivals, 0.85f);
			TestEqual(TEXT("P1.2-B2: 7 batched rivals draw in strictly 1 Draw Call (-6 DC)"), RainActor->GetRivalHaloDrawCallCount(), 1);
			TestEqual(TEXT("P1.2-B2: BatchedRivalHaloCount == 7"), RainActor->GetBatchedRivalHaloCount(), 7);
			const uint64 BatchWrites1 = RainActor->GetRivalHaloMidParamWriteCount();
			for (int32 Frame = 0; Frame < 10; ++Frame)
			{
				RainActor->UpdateBatchedRivalHalos(Rivals, 0.85f);
			}
			TestEqual(TEXT("P1.2-B2: 10 steady-state frames emit 0 redundant RivalHaloBatchMID writes"),
				RainActor->GetRivalHaloMidParamWriteCount(), BatchWrites1);
			RainActor->UpdateBatchedRivalHalos({}, 0.0f);
			TestEqual(TEXT("P1.2-B2: Empty rival list hides batch (0 Draw Calls)"), RainActor->GetRivalHaloDrawCallCount(), 0);
		}

		// 6d. UTourWeatherSubsystem RainLensMID & TireWake MID dirty-checking emits 0 steady-state redundant writes.
		UTourWeatherSubsystem* WxSub = NewObject<UTourWeatherSubsystem>(GetTransientPackage());
		UCameraComponent* TestCam = NewObject<UCameraComponent>(GetTransientPackage());
		if (TestNotNull(TEXT("P1.2-B2: Transient UTourWeatherSubsystem & UCameraComponent constructed"), WxSub) && TestCam)
		{
			WxSub->EnsureRainLensOnCameraForTest(TestCam, 1.0f, 0.34f, 0.65f, 0.20f);
			const uint64 LensWrites1 = WxSub->GetRainLensMidParamWriteCount();
			TestTrue(TEXT("P1.2-B2: Initial RainLens push writes 3 scalar params"), LensWrites1 == 3);
			for (int32 Frame = 0; Frame < 10; ++Frame)
			{
				WxSub->EnsureRainLensOnCameraForTest(TestCam, 1.0f, 0.34f, 0.65f, 0.20f);
			}
			TestEqual(TEXT("P1.2-B2: 10 steady-state RainLens frames emit 0 redundant MID writes"),
				WxSub->GetRainLensMidParamWriteCount(), LensWrites1);

			if (UMaterial* RoadMat = LoadObject<UMaterial>(nullptr, TEXT("/Game/Track/Monza/Materials/M_MonzaAsphalt.M_MonzaAsphalt")))
			{
				UMaterialInstanceDynamic* TestRoadMid = UMaterialInstanceDynamic::Create(RoadMat, GetTransientPackage());
				UMaterialInstanceDynamic* MidArr[] = { TestRoadMid };
				TourWeather::FTireWakeShaderParams WakeP;
				WakeP.ActiveCount = 1;
				WakeP.Pos[0] = FLinearColor(1000.f, 0.f, 40.f, 0.9f);
				WakeP.Dir[0] = FLinearColor(1.f, 0.f, 0.85f, 1.35f);
				WxSub->PushTireWakeParametersForTest(WakeP, MidArr);
				const uint64 WakeWrites1 = WxSub->GetTireWakeMidParamWriteCount();
				TestEqual(TEXT("P1.2-B2: Initial 1-car tire wake push writes only 2 vector params (Pos0+Dir0, skipping 3 inactive slots)"),
					WakeWrites1, uint64(2));
				for (int32 Frame = 0; Frame < 10; ++Frame)
				{
					WxSub->PushTireWakeParametersForTest(WakeP, MidArr);
				}
				TestEqual(TEXT("P1.2-B2: 10 steady-state tire wake frames emit 0 redundant MID writes"),
					WxSub->GetTireWakeMidParamWriteCount(), WakeWrites1);
				// Straight-line motion changes Pos0.R while Dir0 stays constant -> writes ONLY Pos0 (+1, not +2).
				WakeP.Pos[0].R += 65.0f;
				WxSub->PushTireWakeParametersForTest(WakeP, MidArr);
				TestEqual(TEXT("P1.2-B2: Straight-line tire wake update skips unchanged TireWakeDir0 write (+1 only)"),
					WxSub->GetTireWakeMidParamWriteCount(), WakeWrites1 + 1);
			}
		}
	}

	// =========================================================================
	// 7. P1.2-B3 (Wave 2): TourWeatherSubsystem 20 Hz Projection Gate & Async PDE Wiring
	// =========================================================================
	{
		FString WxSrc;
		const FString WxPath = FPaths::ProjectDir() / TEXT("Source/UnrealTour/Rendering/TourWeatherSubsystem.cpp");
		if (TestTrue(TEXT("P1.2-B3: Read TourWeatherSubsystem.cpp"), FFileHelper::LoadFileToString(WxSrc, *WxPath)))
		{
			TestTrue(TEXT("P1.2-B3: StepTrackWetnessFromCars gates 32-wheel projections with Sim->WillStepOnDelta"),
				WxSrc.Contains(TEXT("Sim->WillStepOnDelta(DeltaTime, Env)")));
			TestTrue(TEXT("P1.2-B3: StepTrackWetnessFromCars harvests background PDE non-blockingly via Sim->HarvestAsyncStep"),
				WxSrc.Contains(TEXT("Sim->HarvestAsyncStep(/*bBlockUntilComplete=*/false)")));
			TestTrue(TEXT("P1.2-B3: StepTrackWetnessFromCars dispatches async PDE via Sim->TickAsync"),
				WxSrc.Contains(TEXT("Sim->TickAsync(DeltaTime, Env,")));
			TestFalse(TEXT("P1.2-B3: StepTrackWetnessFromCars no longer blocks GT with synchronous Track->StepWetnessSim"),
				WxSrc.Contains(TEXT("Track->StepWetnessSim(DeltaTime, Env, Passes)")));
		}
	}

	// =========================================================================
	// 8. P1.2-A2 & P1.2-A3 (Wave 2): 55-105 m Distant Wet-Road Tightening & Single-Tap M_PP_RainLens
	// =========================================================================
	{
		FString CoreSrc;
		const FString CorePath = FPaths::ProjectDir() / TEXT("Tools/Track/Materials/TrackMaterialCore.py");
		if (TestTrue(TEXT("P1.2-A2: Read TrackMaterialCore.py"), FFileHelper::LoadFileToString(CoreSrc, *CorePath)))
		{
			TestTrue(TEXT("P1.2-A2: WET_PUDDLE_DIST_RAMP_START_CM == 5500.0 (preserves 0-55 m midfield 100%)"),
				CoreSrc.Contains(TEXT("WET_PUDDLE_DIST_RAMP_START_CM = 5500.0")));
			TestTrue(TEXT("P1.2-A2: WET_PUDDLE_DIST_RAMP_END_CM == 10500.0"),
				CoreSrc.Contains(TEXT("WET_PUDDLE_DIST_RAMP_END_CM = 10500.0")));
			TestTrue(TEXT("P1.2-A2: WET_ANISO_DIST_START_CM == 5500.0 & END_CM == 10500.0"),
				CoreSrc.Contains(TEXT("WET_ANISO_DIST_START_CM = 5500.0")) &&
				CoreSrc.Contains(TEXT("WET_ANISO_DIST_END_CM = 10500.0")));
			TestTrue(TEXT("P1.2-A2: wet_wave_eval early-outs beyond 46 m tire wake range"),
				CoreSrc.Contains(TEXT("camDistCm >= {WET_TIRE_WAKE_FADE_END_CM}")));
		}

		UMaterial* LensMat = LoadObject<UMaterial>(nullptr, TourWeather::Constants::RainLensMatPath);
		if (TestNotNull(TEXT("P1.2-A3: M_PP_RainLens loads cleanly"), LensMat))
		{
			int32 SceneTexNodeCount = 0;
			bool bHasGatedLookup = false;
			bool bHasLegacyAtan2 = false;
			for (const UMaterialExpression* Expr : LensMat->GetExpressions())
			{
				if (Cast<UMaterialExpressionSceneTexture>(Expr) != nullptr)
				{
					++SceneTexNodeCount;
				}
				if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
				{
					if (Custom->Code.Contains(TEXT("SceneTextureLookup(ViewportUVToSceneTextureUV")))
					{
						bHasGatedLookup = true;
					}
					if (Custom->Code.Contains(TEXT("atan2(")))
					{
						bHasLegacyAtan2 = true;
					}
				}
			}
			TestEqual(TEXT("P1.2-A3: M_PP_RainLens uses strictly 1 SceneTexture node (eliminates 4 unconditional 4K fetches)"),
				SceneTexNodeCount, 1);
			TestTrue(TEXT("P1.2-A3: M_PP_RainLens gates bokeh taps via SceneTextureLookup inside droplet branch"),
				bHasGatedLookup);
			TestFalse(TEXT("P1.2-A3: M_PP_RainLens eliminates transcendental atan2 inside Voronoi loops"),
				bHasLegacyAtan2);
		}
	}

	return !HasAnyErrors();
}

#endif
