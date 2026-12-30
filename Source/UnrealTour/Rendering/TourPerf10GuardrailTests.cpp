#include "TourLookDev.h"
#include "../Menu/TourMenuStage.h"
#include "../Track/TourTrack.h"
#include "../Track/TourTrackRegistry.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "StaticMeshResources.h"
#include "Materials/Material.h"
#include "Materials/MaterialInterface.h"
#include "Misc/AutomationTest.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace TourPerf10Guardrails
{
	// Expected P1.0-C2 calibrated VSM sun angular diameters (degrees) and SMRT thrash ceiling.
	constexpr float ExpectedClearSunAngleDeg          =  2.0f;
	constexpr float ExpectedCloudySunAngleDeg         =  4.5f;
	constexpr float ExpectedOvercastSunAngleDeg       =  7.5f;
	constexpr float ExpectedLightRainSunAngleDeg      =  9.0f;
	constexpr float ExpectedHeavyRainSunAngleDeg      = 10.5f;
	constexpr float MaxVsmSafeSunSourceAngleDeg       = 12.0f; // >12 deg thrashes 4K VSM physical page cache
	constexpr float SunAngleToleranceDeg              = 0.05f;

	// Expected P1.0-C1 fixed-function Nanite WPO disable distance (cm).
	constexpr int32 ExpectedNaniteWpoDisableDistCm    = 1;

	// Expected P1.0-C4 Suzuka Ferris Wheel ISM bucket batching constants.
	constexpr int32 ExpectedFerrisGondolaCount        = 28;
	constexpr int32 ExpectedFerrisBucketCount         = 5;
	constexpr int32 ExpectedFerrisPatternLen          = 10;
	constexpr int32 ExpectedFerrisPattern[ExpectedFerrisPatternLen] = { 0, 1, 0, 2, 0, 1, 3, 0, 4, 1 };
	constexpr double ExpectedFerrisRimRadiusCm        = 2500.0;
	constexpr float FerrisTestTickDeltaSec            = 0.05f;
	constexpr double FerrisPositionToleranceCm        = 0.5;

	// Expected P1.0-A caliper skip test pose inputs.
	constexpr float CaliperTestSteerDeg               = 12.0f;
	constexpr float CaliperTestSpinDeg                = 45.0f;
	constexpr float CaliperTestUpdatedSteerDeg        = -9.0f;
	constexpr float CaliperTestUpdatedSpinDeg         = 130.0f;
	constexpr double CaliperTestHubShiftZCm           = 4.5;
	constexpr double CaliperPosToleranceCm            = 0.05;
} // namespace TourPerf10Guardrails

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPerf10GuardrailTest, "UnrealTour.Perf10.PillarsACGuardrails",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPerf10GuardrailTest::RunTest(const FString&)
{
	using namespace TourPerf10Guardrails;
	using namespace TourAtmosphere;
	using namespace TourLookDev;
	using namespace TourTrackRegistry;

	// 1. P1.0-A: Named constant sanity (zero magic-number regression & hysteresis invariants).
	{
		TestEqual(TEXT("P1.0-A: Track shell shadow proxy starts at LOD1 to match HeroClose shell (0 mm self-shadow error)"),
			ATourCarBody::TrackShellShadowProxyMinLodIndex, 1);
		TestTrue(TEXT("P1.0-A: Detail-tier hysteresis bands strictly ordered"),
			ATourCarBody::RivalDetailExitMidDistCm < ATourCarBody::RivalDetailEnterMidDistCm &&
			ATourCarBody::RivalDetailEnterMidDistCm < ATourCarBody::RivalDetailExitFarDistCm &&
			ATourCarBody::RivalDetailExitFarDistCm < ATourCarBody::RivalDetailEnterFarDistCm);
		TestTrue(TEXT("P1.0-A: Wheel HWRT & caliper visibility hysteresis strictly ordered"),
			ATourCarBody::RivalWheelHWRTEnableDistCm < ATourCarBody::RivalWheelHWRTDisableDistCm &&
			ATourCarBody::RivalCaliperShowDistCm < ATourCarBody::RivalCaliperHideDistCm);

		UMaterialInterface* OpaqueMat = ATourCarBody::ResolveOpaqueShadowOnlyMaterial();
		TestNotNull(TEXT("P1.0-A: ResolveOpaqueShadowOnlyMaterial returns valid material"), OpaqueMat);
		if (OpaqueMat)
		{
			TestEqual(TEXT("P1.0-A: Opaque shadow material uses BLEND_Opaque"),
				static_cast<int32>(OpaqueMat->GetBlendMode()), static_cast<int32>(BLEND_Opaque));
			TestFalse(TEXT("P1.0-A: Opaque shadow material is single-sided for hardware backface culling"),
				OpaqueMat->IsTwoSided());
		}
	}

	// 2. P1.0-A runtime check in transient world: GT3 track shadow proxy setup, LOD1 HWRT & mirror preservation,
	//    hidden caliper SetRelativeLocationAndRotation skip + zero-pop sync on restore, and Showroom isolation.
	if (UWorld* TestWorld = UWorld::CreateWorld(EWorldType::None, false))
	{
		const TourVehicleRegistry::FVehicleEntry* Gt3Entry = nullptr;
		for (const TourVehicleRegistry::FVehicleEntry* Entry : TourVehicleRegistry::ByClass(ETourVehicleClass::Gt3))
		{
			if (Entry && Entry->bUsesSplitStaticPackage)
			{
				Gt3Entry = Entry;
				break;
			}
		}
		TestNotNull(TEXT("P1.0-A: At least one split-package GT3 vehicle registered"), Gt3Entry);

		if (Gt3Entry)
		{
			// 2a. On-track GT3 car (!bShowroomHeroLOD)
			ATourCarBody* TrackGt3 = TestWorld->SpawnActorDeferred<ATourCarBody>(
				ATourCarBody::StaticClass(), FTransform::Identity, nullptr, nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
			if (TestNotNull(TEXT("P1.0-A: Track GT3 ATourCarBody spawns"), TrackGt3))
			{
				TrackGt3->SetRequestedVehicle(Gt3Entry);
				TrackGt3->SetShowroomHeroLOD(false);
				TrackGt3->FinishSpawning(FTransform::Identity);
				TrackGt3->DispatchBeginPlay();

				UStaticMeshComponent* ShellComp = TrackGt3->GetStaticShellComponent();
				UStaticMeshComponent* ShellShadowProxy = TrackGt3->GetStaticShellShadowProxyComponent();
				TestTrue(TEXT("P1.0-A: Track GT3 enables decoupled opaque shadow proxies"),
					TrackGt3->IsUsingTrackShadowProxies());
				if (TestNotNull(TEXT("P1.0-A: StaticShell present"), ShellComp) &&
					TestNotNull(TEXT("P1.0-A: StaticShellShadowProxy present"), ShellShadowProxy))
				{
					// Main shell keeps lossless LOD1 raster + HWRT BLAS + ContactShadow, drops VSM shadow casting.
					TestFalse(TEXT("P1.0-A: Track GT3 StaticShell delegates shadow casting to proxy"),
						ShellComp->CastShadow != 0);
					TestTrue(TEXT("P1.0-A: Track GT3 StaticShell preserves HWRT reflections"),
						ShellComp->bVisibleInRayTracing != 0);
					TestTrue(TEXT("P1.0-A: Track GT3 StaticShell preserves ContactShadow"),
						ShellComp->bCastContactShadow != 0);
					TestEqual(TEXT("P1.0-A: Track GT3 StaticShell stays locked to LOD1 (ForcedLodModel=2)"),
						ShellComp->ForcedLodModel, ATourCarBody::TrackShellHeroCloseForcedLodModel);

					// Shadow proxy: LOD-matched (LOD1 HeroClose), opaque depth-only materials on non-translucent slots, hidden from main/depth/HWRT.
					TestTrue(TEXT("P1.0-A: ShellShadowProxy casts hidden shadow"),
						ShellShadowProxy->CastShadow != 0 && ShellShadowProxy->bCastHiddenShadow != 0);
					TestFalse(TEXT("P1.0-A: ShellShadowProxy excluded from main & depth prepass"),
						ShellShadowProxy->bRenderInMainPass != 0 || ShellShadowProxy->bRenderInDepthPass != 0);
					TestFalse(TEXT("P1.0-A: ShellShadowProxy excluded from HWRT TLAS"),
						ShellShadowProxy->bVisibleInRayTracing != 0);
					TestFalse(TEXT("P1.0-A: ShellShadowProxy excluded from DistanceFieldLighting"),
						ShellShadowProxy->bAffectDistanceFieldLighting != 0);
					if (TrackGt3->IsUsingDedicatedShadowProxyMesh())
					{
						UStaticMesh* ProxyMesh = ShellShadowProxy->GetStaticMesh();
						TestTrue(TEXT("Wave 2.2B B2: Dedicated watertight shadow proxy differs from visual shell"),
							ProxyMesh != nullptr && ProxyMesh != ShellComp->GetStaticMesh());
						TestEqual(TEXT("Wave 2.2B B2: Dedicated shadow proxy uses single LOD0 (ForcedLodModel=1)"),
							ShellShadowProxy->ForcedLodModel, 1);
						if (ProxyMesh && ProxyMesh->GetRenderData() && ProxyMesh->GetRenderData()->LODResources.Num() > 0)
						{
							const int32 ProxyTris = ProxyMesh->GetRenderData()->LODResources[0].GetNumTriangles();
							TestTrue(FString::Printf(TEXT("Wave 2.2B B2: Dedicated shadow proxy tris (%d) in [%d, %d]"),
								ProxyTris, ATourCarBody::DedicatedShadowProxyMinTris, ATourCarBody::DedicatedShadowProxyMaxTris),
								ProxyTris >= ATourCarBody::DedicatedShadowProxyMinTris && ProxyTris <= ATourCarBody::DedicatedShadowProxyMaxTris);
						}
					}
					else
					{
						TestEqual(TEXT("P1.0-A: ShellShadowProxy MinLOD matches HeroClose LOD1"),
							ShellShadowProxy->MinLOD, ATourCarBody::TrackShellShadowProxyMinLodIndex);
						TestEqual(TEXT("P1.0-A: ShellShadowProxy ForcedLodModel matches StaticShell ForcedLodModel"),
							ShellShadowProxy->ForcedLodModel, ShellComp->ForcedLodModel);
					}

					bool bAllNonTranslucentSlotsOpaqueSingleSided = true;
					const int32 NumShellSlots = ShellShadowProxy->GetNumMaterials();
					for (int32 SlotIdx = 0; SlotIdx < NumShellSlots; ++SlotIdx)
					{
						UMaterialInterface* Mat = ShellShadowProxy->GetMaterial(SlotIdx);
						if (!Mat || IsTranslucentBlendMode(Mat->GetBlendMode()))
						{
							continue;
						}
						if (Mat->GetBlendMode() != BLEND_Opaque || Mat->IsTwoSided())
						{
							bAllNonTranslucentSlotsOpaqueSingleSided = false;
						}
					}
					TestTrue(TEXT("P1.0-A: ShellShadowProxy overrides all non-translucent slots to opaque single-sided"),
						bAllNonTranslucentSlotsOpaqueSingleSided);
				}

				for (int32 Corner = 0; Corner < 4; ++Corner)
				{
					UStaticMeshComponent* WheelComp = TrackGt3->GetStaticWheelComponent(Corner);
					if (TestNotNull(TEXT("P1.0-A: StaticWheel present"), WheelComp))
					{
						TestTrue(TEXT("P1.0-A: Opaque StaticWheel casts shadow directly (zero extra wheel-proxy occlusion bloat)"),
							WheelComp->CastShadow != 0);
					}
				}

				// Hidden caliper transform skip + restore sync
				const FVector InitialHub = TrackGt3->Layout().Hub(0);
				TrackGt3->SetWheelPose(0, CaliperTestSteerDeg, CaliperTestSpinDeg, InitialHub);
				UStaticMeshComponent* Caliper0 = TrackGt3->GetStaticCaliperComponent(0);
				if (TestNotNull(TEXT("P1.0-A: StaticCaliper[0] present"), Caliper0))
				{
					const FVector LocBeforeHide = Caliper0->GetRelativeLocation();
					TrackGt3->SetCaliperVisibilityForTest(false);
					TestFalse(TEXT("P1.0-A: Calipers marked hidden"), TrackGt3->AreCalipersVisible());

					const FVector ShiftedHub = InitialHub + FVector(0.0, 0.0, CaliperTestHubShiftZCm);
					const uint64 SkipsBefore = TrackGt3->GetSkippedHiddenCaliperPoseWrites();
					TrackGt3->SetWheelPose(0, CaliperTestUpdatedSteerDeg, CaliperTestUpdatedSpinDeg, ShiftedHub);
					TestEqual(TEXT("P1.0-A: Hidden caliper SetWheelPose increments skip counter"),
						TrackGt3->GetSkippedHiddenCaliperPoseWrites(), SkipsBefore + 1);
					TestTrue(TEXT("P1.0-A: Hidden caliper relative transform not written while hidden"),
						Caliper0->GetRelativeLocation().Equals(LocBeforeHide, CaliperPosToleranceCm));

					// Restoring visibility immediately syncs caliper to the latest cached hub pose.
					TrackGt3->SetCaliperVisibilityForTest(true);
					TestTrue(TEXT("P1.0-A: Restored caliper immediately syncs to latest hub location"),
						Caliper0->GetRelativeLocation().Equals(ShiftedHub, CaliperPosToleranceCm));
				}
			}

			// 2b. Showroom hero GT3 car (bShowroomHeroLOD == true) leaves proxy ownership to ATourMenuStage.
			ATourCarBody* ShowroomGt3 = TestWorld->SpawnActorDeferred<ATourCarBody>(
				ATourCarBody::StaticClass(), FTransform::Identity, nullptr, nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
			if (TestNotNull(TEXT("P1.0-A: Showroom GT3 ATourCarBody spawns"), ShowroomGt3))
			{
				ShowroomGt3->SetRequestedVehicle(Gt3Entry);
				ShowroomGt3->SetShowroomHeroLOD(true);
				ShowroomGt3->FinishSpawning(FTransform::Identity);
				ShowroomGt3->DispatchBeginPlay();
				TestFalse(TEXT("P1.0-A: Showroom hero does not activate track shadow proxies"),
					ShowroomGt3->IsUsingTrackShadowProxies());
			}
		}

		// 3. P1.0-C4: Suzuka Ferris Wheel 5-bucket ISM batching runtime verification.
		{
			ATourTrack* Track = TestWorld->SpawnActorDeferred<ATourTrack>(
				ATourTrack::StaticClass(), FTransform::Identity, nullptr, nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
			if (TestNotNull(TEXT("P1.0-C4: Transient ATourTrack spawns"), Track))
			{
				Track->SetDeferGeometryBuild(true);
				Track->FinishSpawning(FTransform::Identity);

				const FTransform HubXf(FRotator::ZeroRotator, FVector(10000.0, 20000.0, 4100.0), FVector::OneVector);
				auto* Rotor = NewObject<UStaticMeshComponent>(Track, TEXT("TestFerrisRotor"));
				Rotor->SetMobility(EComponentMobility::Movable);
				Rotor->SetWorldTransform(HubXf);
				Rotor->RegisterComponent();

				TArray<UStaticMeshComponent*> Buckets;
				Buckets.Reserve(ExpectedFerrisBucketCount);
				int32 TotalInstances = 0;
				for (int32 B = 0; B < ExpectedFerrisBucketCount; ++B)
				{
					auto* BucketISM = NewObject<UInstancedStaticMeshComponent>(
						Track, *FString::Printf(TEXT("TestFerrisBucket_%d"), B));
					BucketISM->SetMobility(EComponentMobility::Movable);
					BucketISM->bEvaluateWorldPositionOffset = false;
					BucketISM->bWorldPositionOffsetWritesVelocity = false;
					BucketISM->bEvaluateWorldPositionOffsetInRayTracing = false;
					BucketISM->WorldPositionOffsetDisableDistance = ExpectedNaniteWpoDisableDistCm;
					BucketISM->UpdateInitialEvaluateWorldPositionOffset();

					TArray<FTransform> InitXforms;
					for (int32 S = 0; S < ExpectedFerrisGondolaCount; ++S)
					{
						if (ExpectedFerrisPattern[S % ExpectedFerrisPatternLen] == B)
						{
							const double A = UE_DOUBLE_TWO_PI * double(S) / double(ExpectedFerrisGondolaCount);
							const FVector Pin = HubXf.GetLocation() + FVector(
								FMath::Cos(A) * ExpectedFerrisRimRadiusCm, 0.0, FMath::Sin(A) * ExpectedFerrisRimRadiusCm);
							InitXforms.Emplace(HubXf.GetRotation(), Pin, FVector::OneVector);
						}
					}
					BucketISM->AddInstances(InitXforms, false, true, false);
					BucketISM->RegisterComponent();
					TotalInstances += BucketISM->GetInstanceCount();
					Buckets.Add(BucketISM);
				}
				TestEqual(TEXT("P1.0-C4: 5 ISM buckets hold all 28 Suzuka Ferris Wheel gondolas"),
					TotalInstances, ExpectedFerrisGondolaCount);

				Track->RegisterSuzukaFerrisWheel(Rotor, HubXf, MoveTemp(Buckets));
				const FQuat RotorBefore = Rotor->GetComponentQuat();
				Track->Tick(FerrisTestTickDeltaSec);
				TestFalse(TEXT("P1.0-C4: Ferris rotor advances cleanly on Tick"),
					Rotor->GetComponentQuat().Equals(RotorBefore, 1.e-6));

				// Verify updated gondola instances preserve exact 25 m rim radius and upright orientation.
				TInlineComponentArray<UInstancedStaticMeshComponent*> TrackISMs;
				Track->GetComponents<UInstancedStaticMeshComponent>(TrackISMs);
				bool bAllInstancesValid = true;
				for (UInstancedStaticMeshComponent* ISM : TrackISMs)
				{
					if (!ISM) continue;
					TestFalse(TEXT("P1.0-C1: Ferris bucket ISM disables WPO"), ISM->bEvaluateWorldPositionOffset);
					TestFalse(TEXT("P1.0-C1: Ferris bucket ISM disables WPO velocity writes"),
						ISM->bWorldPositionOffsetWritesVelocity);
					TestEqual(TEXT("P1.0-C1: Ferris bucket ISM WorldPositionOffsetDisableDistance == 1 cm"),
						ISM->WorldPositionOffsetDisableDistance, ExpectedNaniteWpoDisableDistCm);
					for (int32 InstIdx = 0; InstIdx < ISM->GetInstanceCount(); ++InstIdx)
					{
						FTransform InstXf;
						if (!ISM->GetInstanceTransform(InstIdx, InstXf, true))
						{
							bAllInstancesValid = false;
							continue;
						}
						const double DistToHub = FVector::Dist(InstXf.GetLocation(), HubXf.GetLocation());
						if (!FMath::IsNearlyEqual(DistToHub, ExpectedFerrisRimRadiusCm, FerrisPositionToleranceCm) ||
							!InstXf.GetRotation().Equals(HubXf.GetRotation(), 1.e-4))
						{
							bAllInstancesValid = false;
						}
					}
				}
				TestTrue(TEXT("P1.0-C4: All 28 batched ISM gondola instances remain upright at exact 25 m rim radius"),
					bAllInstancesValid);
			}
		}

		TestWorld->DestroyWorld(false);
	}

	// 4. P1.0-C2: VSM SunSourceAngleDeg calibration & strict monotonicity across all circuits x ToD x bCloudsVisible.
	{
		const ETourResolvedTimeOfDay Tods[] = {
			ETourResolvedTimeOfDay::Morning,
			ETourResolvedTimeOfDay::Noon,
			ETourResolvedTimeOfDay::Dusk
		};
		for (const FTourTrackDescriptor& TrackDesc : TourTrackRegistry::All())
		{
			for (const ETourResolvedTimeOfDay Tod : Tods)
			{
				for (const bool bClouds : { true, false })
				{
					const FTourAtmosphereRecipe ClearR =
						FTourLookDev::BuildAtmosphereRecipeForState(TrackDesc.CircuitId, Tod, ETourResolvedWeatherState::Clear, bClouds);
					const FTourAtmosphereRecipe CloudyR =
						FTourLookDev::BuildAtmosphereRecipeForState(TrackDesc.CircuitId, Tod, ETourResolvedWeatherState::Cloudy, bClouds);
					const FTourAtmosphereRecipe OvercastR =
						FTourLookDev::BuildAtmosphereRecipeForState(TrackDesc.CircuitId, Tod, ETourResolvedWeatherState::Overcast, bClouds);
					const FTourAtmosphereRecipe LightRainR =
						FTourLookDev::BuildAtmosphereRecipeForState(TrackDesc.CircuitId, Tod, ETourResolvedWeatherState::LightRain, bClouds);
					const FTourAtmosphereRecipe HeavyRainR =
						FTourLookDev::BuildAtmosphereRecipeForState(TrackDesc.CircuitId, Tod, ETourResolvedWeatherState::HeavyRain, bClouds);

					const FString Label = FString::Printf(TEXT("%s/%s/clouds=%d"),
						*TrackDesc.TrackId.ToString(), ResolvedTimeOfDayId(Tod), bClouds ? 1 : 0);

					TestTrue(FString::Printf(TEXT("P1.0-C2: %s strict monotonic SunSourceAngleDeg"), *Label),
						ClearR.SunSourceAngleDeg < CloudyR.SunSourceAngleDeg &&
						CloudyR.SunSourceAngleDeg < OvercastR.SunSourceAngleDeg &&
						OvercastR.SunSourceAngleDeg < LightRainR.SunSourceAngleDeg &&
						LightRainR.SunSourceAngleDeg < HeavyRainR.SunSourceAngleDeg);
					TestTrue(FString::Printf(TEXT("P1.0-C2: %s HeavyRain SunSourceAngleDeg <= 12.0 deg VSM ceiling"), *Label),
						HeavyRainR.SunSourceAngleDeg <= MaxVsmSafeSunSourceAngleDeg);

					if (bClouds)
					{
						if (Tod != ETourResolvedTimeOfDay::Dusk)
						{
							TestTrue(FString::Printf(TEXT("P1.0-C2: %s Clear=2.0 Cloudy=4.5"), *Label),
								FMath::IsNearlyEqual(ClearR.SunSourceAngleDeg, ExpectedClearSunAngleDeg, SunAngleToleranceDeg) &&
								FMath::IsNearlyEqual(CloudyR.SunSourceAngleDeg, ExpectedCloudySunAngleDeg, SunAngleToleranceDeg));
						}
						TestTrue(FString::Printf(TEXT("P1.0-C2: %s Overcast=7.5 LightRain=9.0 HeavyRain=10.5"), *Label),
							FMath::IsNearlyEqual(OvercastR.SunSourceAngleDeg, ExpectedOvercastSunAngleDeg, SunAngleToleranceDeg) &&
							FMath::IsNearlyEqual(LightRainR.SunSourceAngleDeg, ExpectedLightRainSunAngleDeg, SunAngleToleranceDeg) &&
							FMath::IsNearlyEqual(HeavyRainR.SunSourceAngleDeg, ExpectedHeavyRainSunAngleDeg, SunAngleToleranceDeg));
					}
				}
			}
		}
	}

	// 5. P1.0-C3: Verify unified TrackMaterialCore owns the single WetEval CSE prefix (0 duplicate trig)
	//    and all 4 circuit material scripts delegate cleanly to TrackMaterialCore without local duplicates.
	{
		const FString CoreRelPath(TEXT("Tools/Track/Materials/TrackMaterialCore.py"));
		FString CoreText;
		const FString CoreFullPath = FPaths::ProjectDir() / CoreRelPath;
		TestTrue(TEXT("P1.0-C3: Read unified TrackMaterialCore.py"),
			FFileHelper::LoadFileToString(CoreText, *CoreFullPath));
		TestTrue(TEXT("P1.0-C3: TrackMaterialCore.py defines shared WetEval CSE prefix"),
			CoreText.Contains(TEXT("P1.0-C3 Shared WetEval CSE Prefix")));

		int32 CorePuddleTrigCount = 0;
		int32 CoreSearchPos = 0;
		const FString Needle(TEXT("sin(WPos.x *"));
		while ((CoreSearchPos = CoreText.Find(Needle, ESearchCase::CaseSensitive, ESearchDir::FromStart, CoreSearchPos)) != INDEX_NONE)
		{
			++CorePuddleTrigCount;
			CoreSearchPos += Needle.Len();
		}
		TestEqual(TEXT("P1.0-C3: TrackMaterialCore.py evaluates organic puddle sin(WPos.x) exactly once"),
			CorePuddleTrigCount, 1);

		const TCHAR* Scripts[] = {
			TEXT("Tools/Track/CreateTrackMaterials.py"),
			TEXT("Tools/Track/Spa/CreateSpaMaterials.py"),
			TEXT("Tools/Track/Suzuka/CreateSuzukaMaterials.py"),
			TEXT("Tools/Track/Monza/CreateMonzaMaterials.py"),
		};
		for (const TCHAR* RelPath : Scripts)
		{
			FString ScriptText;
			const FString FullPath = FPaths::ProjectDir() / RelPath;
			TestTrue(FString::Printf(TEXT("P1.0-C3: Read material script %s"), RelPath),
				FFileHelper::LoadFileToString(ScriptText, *FullPath));
			TestTrue(FString::Printf(TEXT("P1.0-C3: %s delegates to Materials.TrackMaterialCore"), RelPath),
				ScriptText.Contains(TEXT("Materials.TrackMaterialCore")));
			TestFalse(FString::Printf(TEXT("P1.0-C3: %s has 0 duplicated puddle trig"), RelPath),
				ScriptText.Contains(Needle));
		}
	}

	return !HasAnyErrors();
}

#endif
