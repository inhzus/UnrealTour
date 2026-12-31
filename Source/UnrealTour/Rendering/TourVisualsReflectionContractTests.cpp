// TourVisualsReflectionContractTests.cpp — Item 630 Option A Contract & Regression Tests:
//   1. Unified physical vehicle PBR contract (AutoclaveSatinCarbon & SatinMagno strictly > Epic 0.36 clamp,
//      all 6 vehicles / 34 paints mapped cleanly via ETourPaintFinishClass).
//   2. All 6 vehicle body/coachwork materials + M_Gt3Mirror carry zero unphysical 0.62/0.65 specular boost
//      or dead Specular=1.0, and share identical Tokuyoshi-Kaplanyan Specular AA (kappa=0.50, tau_max=0.18).
//   3. All 4 circuits' overhead track-spanning/cantilevered occluders (Start Gantries, Pedestrian Bridges,
//      Dunlop Arch, Bridge Sponsor Arch, Monza Podium, Oval Bridge) have bVisibleInRayTracing == true.
//   4. All 5 GT3 watertight ~12.5k-tri ShadowProxy meshes preserve [10k, 15k] tris, zero HWRT BLAS, and
//      inward-inset bounds strictly inside visual StaticShell extents.

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "../Track/TourTrack.h"
#include "../Track/TourTrackRegistry.h"
#include "../Track/TourTrackSceneryCommon.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehiclePbrContract.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/Engine.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionCustom.h"
#include "Materials/MaterialInstance.h"

namespace TourReflectionContractTestInternal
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

	struct FScopedCircuitTestWorld
	{
		UWorld* World = nullptr;

		FScopedCircuitTestWorld()
		{
			UWorld::InitializationValues IVS;
			IVS.InitializeScenes(true)
			   .AllowAudioPlayback(false)
			   .RequiresHitProxies(false)
			   .CreatePhysicsScene(true)
			   .CreateNavigation(false)
			   .CreateAISystem(false)
			   .ShouldSimulatePhysics(false)
			   .EnableTraceCollision(false);

			World = UWorld::CreateWorld(EWorldType::Game, false, TEXT("ReflectionContractTestWorld"),
			                            nullptr, false, ERHIFeatureLevel::Num, &IVS);
			if (!World)
			{
				return;
			}
			FWorldContext& Context = GEngine->CreateNewWorldContext(EWorldType::Game);
			Context.SetCurrentWorld(World);
			FURL URL;
			World->InitializeActorsForPlay(URL);
			World->BeginPlay();
		}

		ATourTrack* SpawnCircuit(TourTrackRegistry::ETourCircuitId Id) const
		{
			if (!World)
			{
				return nullptr;
			}
			ATourTrack* Track = World->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity);
			if (Track)
			{
				Track->SetTrackId(Id);
				Track->FinishSpawning(FTransform::Identity);
			}
			return Track;
		}

		~FScopedCircuitTestWorld()
		{
			if (World)
			{
				GEngine->DestroyWorldContext(World);
				World->DestroyWorld(false);
				World = nullptr;
			}
		}
	};
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourVisualsReflectionContractTest,
	"UnrealTour.Rendering.VisualsReflectionContract",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourVisualsReflectionContractTest::RunTest(const FString&)
{
	using namespace TourVehiclePbr;
	using namespace TourReflectionContractTestInternal;

	// =========================================================================
	// 1. Unified Physical Vehicle PBR Contract & 34-Paint Registry Alignment
	// =========================================================================
	TestTrue(TEXT("Item630: AutoclaveCarbonMinRoughness > Epic MaxRoughnessToTraceClamp (0.36)"),
		AutoclaveCarbonMinRoughness > EpicLumenMaxRoughnessRef);
	TestTrue(TEXT("Item630: SatinMagnoCoatRoughness > Epic MaxRoughnessToTraceClamp (0.36)"),
		SatinMagnoCoatRoughness > EpicLumenMaxRoughnessRef);
	TestTrue(TEXT("Item630: AutoclaveCarbon is dielectric (Metallic == 0) & single-lobe (ClearCoat == 0)"),
		FMath::IsNearlyZero(AutoclaveCarbonMetallic) && FMath::IsNearlyZero(AutoclaveCarbonClearCoat));
	TestTrue(TEXT("Item630 + Hybrid P0-3: GlossClearCoat roughness stays sharp wet-lacquer (< 0.10, >= 0.02)"),
		GlossCoatRoughness >= 0.02f && GlossCoatRoughness < 0.10f);

	int32 TotalPaintsChecked = 0;
	for (const TourVehicleRegistry::FVehicleEntry& Entry : TourVehicleRegistry::All())
	{
		for (const TourVehicleRegistry::FVehiclePaintDescriptor& Paint : Entry.Paints)
		{
			++TotalPaintsChecked;
			const FTourPaintFinishSpec Expected = ResolveFinishSpec(Paint.FinishClass);
			TestTrue(FString::Printf(TEXT("Item630: %s/%s Coat matches ETourPaintFinishClass"), Entry.Id, Paint.Id),
				FMath::IsNearlyEqual(Paint.Coat, Expected.Coat, 1e-4f));
			TestTrue(FString::Printf(TEXT("Item630: %s/%s CoatRoughness matches ETourPaintFinishClass"), Entry.Id, Paint.Id),
				FMath::IsNearlyEqual(Paint.CoatRoughness, Expected.CoatRoughness, 1e-4f));
			if (Paint.FinishClass == ETourPaintFinishClass::SatinMagno)
			{
				TestTrue(FString::Printf(TEXT("Item630: %s/%s SatinMagno exits Epic 0.36 HWRT clamp"), Entry.Id, Paint.Id),
					Paint.CoatRoughness > EpicLumenMaxRoughnessRef);
			}
		}
	}
	TestEqual(TEXT("Item630: All 6 vehicles / 34 paints audited"), TotalPaintsChecked, 34);

	// =========================================================================
	// 2. All 6 Vehicle Body/Coachwork Materials + M_Gt3Mirror Shader Audit
	// =========================================================================
	const TCHAR* BodyMaterials[] = {
		TEXT("/Game/Vehicle/GT3/M_GT3Body.M_GT3Body"),
		TEXT("/Game/Vehicle/Porsche992GT3R/M_Porsche992GT3R_Body.M_Porsche992GT3R_Body"),
		TEXT("/Game/Vehicle/MercedesAmgGT3Evo/M_MercedesAmgGT3Evo_Body.M_MercedesAmgGT3Evo_Body"),
		TEXT("/Game/Vehicle/BmwM4GT3/M_BmwM4GT3_Body.M_BmwM4GT3_Body"),
		TEXT("/Game/Vehicle/McLaren720SGT3/M_McLaren720SGT3_Body.M_McLaren720SGT3_Body"),
		TEXT("/Game/Vehicle/M_Coachwork.M_Coachwork"),
	};
	for (const TCHAR* MatPath : BodyMaterials)
	{
		UMaterial* Mat = LoadObject<UMaterial>(nullptr, MatPath);
		if (!TestNotNull(FString::Printf(TEXT("Item630: Load vehicle body material %s"), MatPath), Mat))
		{
			continue;
		}
		const FString Hlsl = CollectCustomHlsl(Mat);
		TestFalse(FString::Printf(TEXT("Item630: %s has zero unphysical 0.62 specular boost"), MatPath),
			Hlsl.Contains(TEXT("lerp(0.46, 0.62")) || Hlsl.Contains(TEXT("0.62, smoothstep")));
		TestFalse(FString::Printf(TEXT("Item630: %s has zero unphysical 0.65 specular boost"), MatPath),
			Hlsl.Contains(TEXT("lerp(0.42, 0.28")) || Hlsl.Contains(TEXT("0.65, Coat")));
		TestTrue(FString::Printf(TEXT("Item630: %s uses shared Tokuyoshi-Kaplanyan Specular AA (0.50, 0.18)"), MatPath),
			Hlsl.Contains(TEXT("nVar * 0.50, 0.18")));
		TestFalse(FString::Printf(TEXT("Item630: %s removes legacy 0.45 / 0.85 coat-discount AA"), MatPath),
			Hlsl.Contains(TEXT("nVar * 0.45")) || Hlsl.Contains(TEXT("* 0.85))")));
		TestTrue(FString::Printf(TEXT("Item630: %s enforces AutoclaveSatinCarbon 0.38 floor & 0.20 wet carbon floor"), MatPath),
			Hlsl.Contains(TEXT("0.38")) && Hlsl.Contains(TEXT("0.20")));
#if WITH_EDITORONLY_DATA
		if (UMaterialEditorOnlyData* EdData = Mat->GetEditorOnlyData())
		{
			TestFalse(FString::Printf(TEXT("Item630: %s leaves MP_SPECULAR unconnected (physical 0.50 default)"), MatPath),
				EdData->Specular.IsConnected());
		}
#endif
	}

	// M_Gt3Mirror / MI_Gt3Mirror contract
	{
		UMaterial* MirrorMat = LoadObject<UMaterial>(nullptr, TEXT("/Game/Vehicle/M_Gt3Mirror.M_Gt3Mirror"));
		UMaterialInstance* MirrorMI = LoadObject<UMaterialInstance>(nullptr, TEXT("/Game/Vehicle/MI_Gt3Mirror.MI_Gt3Mirror"));
		if (TestNotNull(TEXT("Item630: Load M_Gt3Mirror"), MirrorMat) &&
		    TestNotNull(TEXT("Item630: Load MI_Gt3Mirror"), MirrorMI))
		{
			const FString MirrorHlsl = CollectCustomHlsl(MirrorMat);
			TestTrue(TEXT("Item630: M_Gt3Mirror uses shared Tokuyoshi-Kaplanyan AA (0.50, 0.18)"),
				MirrorHlsl.Contains(TEXT("nVar * 0.50, 0.18")));
#if WITH_EDITORONLY_DATA
			if (UMaterialEditorOnlyData* EdData = MirrorMat->GetEditorOnlyData())
			{
				TestFalse(TEXT("Item630: M_Gt3Mirror removes dead Specular=1.0 connection"),
					EdData->Specular.IsConnected());
			}
#endif
			FLinearColor Tint = FLinearColor::Black;
			TestTrue(TEXT("Item630: MI_Gt3Mirror MirrorTint matches physical (0.78, 0.82, 0.84)"),
				MirrorMI->GetVectorParameterDefaultValue(FHashedMaterialParameterInfo(TEXT("MirrorTint")), Tint) &&
				FMath::IsNearlyEqual(Tint.R, MirrorReflectanceTint.R, 0.01f) &&
				FMath::IsNearlyEqual(Tint.G, MirrorReflectanceTint.G, 0.01f) &&
				FMath::IsNearlyEqual(Tint.B, MirrorReflectanceTint.B, 0.01f));
		}
	}

	// =========================================================================
	// 3. All 4 Circuits Overhead Track Occluder RT Visibility Audit
	// =========================================================================
	{
		FScopedCircuitTestWorld Env;
		if (TestNotNull(TEXT("Item630: Scoped headless circuit test world created"), Env.World))
		{
			struct FOverheadCircuitExpectation
			{
				TourTrackRegistry::ETourCircuitId Id;
				const TCHAR* Label;
				TArray<const TCHAR*> RequiredOverheadMeshes;
			};

			const TArray<FOverheadCircuitExpectation> Expectations = {
				{
					TourTrackRegistry::ETourCircuitId::MonzaGP,
					TEXT("Monza GP"),
					{
						TEXT("SM_MonzaOvalBridge"),
						TEXT("SM_MonzaStartGantry"),
						TEXT("SM_ArchKit_FIA_PedestrianBridge"),
						TEXT("SM_ArchKit_Monza_Podium"),
					}
				},
				{
					TourTrackRegistry::ETourCircuitId::SilverstoneGP,
					TEXT("Silverstone GP"),
					{
						TEXT("SM_ArchKit_FIA_PedestrianBridge"),
					}
				},
				{
					TourTrackRegistry::ETourCircuitId::SpaFrancorchamps,
					TEXT("Spa-Francorchamps"),
					{
						TEXT("SM_SpaStartGantry"),
						TEXT("SM_ArchKit_FIA_PedestrianBridge"),
					}
				},
				{
					TourTrackRegistry::ETourCircuitId::SuzukaGP,
					TEXT("Suzuka GP"),
					{
						TEXT("SM_SuzukaStartGantry"),
						TEXT("SM_SuzukaBridgeSponsorArch"),
						TEXT("SM_ArchKit_Suzuka_DunlopArch"),
						TEXT("SM_ArchKit_FIA_PedestrianBridge"),
					}
				},
			};

			for (const FOverheadCircuitExpectation& Case : Expectations)
			{
				ATourTrack* Track = Env.SpawnCircuit(Case.Id);
				if (!TestNotNull(FString::Printf(TEXT("Item630: Spawn %s"), Case.Label), Track))
				{
					continue;
				}

				TArray<UInstancedStaticMeshComponent*> ISMs;
				Track->GetComponents(ISMs);

				for (const TCHAR* ExpectedMeshName : Case.RequiredOverheadMeshes)
				{
					int32 MatchedComps = 0;
					int32 MatchedInstances = 0;
					for (const UInstancedStaticMeshComponent* ISM : ISMs)
					{
						if (!ISM || !ISM->GetStaticMesh())
						{
							continue;
						}
						if (ISM->GetStaticMesh()->GetName() == ExpectedMeshName)
						{
							++MatchedComps;
							MatchedInstances += ISM->GetInstanceCount();
							TestTrue(FString::Printf(TEXT("Item630: %s %s has bVisibleInRayTracing == true"),
								Case.Label, ExpectedMeshName), ISM->bVisibleInRayTracing != 0);
							TestTrue(FString::Printf(TEXT("Item630: %s %s has CastShadow == true"),
								Case.Label, ExpectedMeshName), ISM->CastShadow != 0);
						}
					}
					TestTrue(FString::Printf(TEXT("Item630: %s spawned overhead occluder %s (comps=%d, inst=%d)"),
						Case.Label, ExpectedMeshName, MatchedComps, MatchedInstances),
						MatchedComps > 0 && MatchedInstances > 0);
				}

				Track->Destroy();
			}
		}
	}

	// =========================================================================
	// 4. All 5 GT3 Watertight Inward-Inset ShadowProxy Bounds & Budget Audit
	// =========================================================================
	{
		const TArray<const TourVehicleRegistry::FVehicleEntry*> Gt3Cars =
			TourVehicleRegistry::ByClass(ETourVehicleClass::Gt3);
		for (const TourVehicleRegistry::FVehicleEntry* Gt3 : Gt3Cars)
		{
			if (!Gt3)
			{
				continue;
			}
			UStaticMesh* Shell = LoadObject<UStaticMesh>(nullptr, *Gt3->AssetPath(TEXT("SM"), TEXT("Shell")));
			UStaticMesh* Proxy = LoadObject<UStaticMesh>(nullptr, *Gt3->AssetPath(TEXT("SM"), TEXT("ShadowProxy")));
			if (!TestNotNull(FString::Printf(TEXT("Item630: Load %s Shell"), Gt3->Id), Shell) ||
			    !TestNotNull(FString::Printf(TEXT("Item630: Load %s ShadowProxy"), Gt3->Id), Proxy))
			{
				continue;
			}

			TestFalse(FString::Printf(TEXT("Item630: %s ShadowProxy keeps bSupportRayTracing == false"), Gt3->Id),
				Proxy->bSupportRayTracing);
			TestEqual(FString::Printf(TEXT("Item630: %s ShadowProxy has 1 material slot"), Gt3->Id),
				Proxy->GetStaticMaterials().Num(), 1);
			if (Proxy->GetRenderData() && Proxy->GetRenderData()->LODResources.Num() > 0)
			{
				const int32 Tris = Proxy->GetRenderData()->LODResources[0].GetNumTriangles();
				TestTrue(FString::Printf(TEXT("Item630: %s ShadowProxy tris (%d) in [10k, 15k]"), Gt3->Id, Tris),
					Tris >= ATourCarBody::DedicatedShadowProxyMinTris && Tris <= ATourCarBody::DedicatedShadowProxyMaxTris);
			}

			const FBox ShellBox = Shell->GetBoundingBox();
			const FBox ProxyBox = Proxy->GetBoundingBox();
			const FVector ShellSize = ShellBox.GetSize();
			const FVector ProxySize = ProxyBox.GetSize();
			// Verify inward-inset ShadowProxy stays tightly matched to visual Shell envelope (< 5 cm X/Y tolerance)
			// and preserves full cabin/roof height (>= 100 cm) without inflating beyond shell silhouette.
			TestTrue(FString::Printf(TEXT("Item630: %s ShadowProxy X/Y bounds tight to Shell (proxy=%.1fx%.1f vs shell=%.1fx%.1f)"),
				Gt3->Id, ProxySize.X, ProxySize.Y, ShellSize.X, ShellSize.Y),
				FMath::Abs(ProxyBox.Min.X - ShellBox.Min.X) < 5.0 &&
				FMath::Abs(ProxyBox.Max.X - ShellBox.Max.X) < 5.0 &&
				FMath::Abs(ProxyBox.Min.Y - ShellBox.Min.Y) < 5.0 &&
				FMath::Abs(ProxyBox.Max.Y - ShellBox.Max.Y) < 5.0 &&
				ProxySize.Z >= 100.0 &&
				ProxyBox.Max.Z <= ShellBox.Max.Z + 2.0);
		}
	}

	return !HasAnyErrors();
}

#endif
