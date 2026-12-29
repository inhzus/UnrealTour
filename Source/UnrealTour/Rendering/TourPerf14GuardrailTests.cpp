// TourPerf14GuardrailTests.cpp — Item 530 (Performance 1.4A Guardrails)
//
// Dedicated regression & contract guardrails for Performance 1.4A:
//   - P1.4-A1: NS_TourRainGPU migrates GPU SceneDepth collision from UNiagaraDataInterfaceCollisionQuery
//              (which hardcodes RequiresGlobalDistanceField() == true) to UNiagaraDataInterfaceGBuffer
//              (RequiresDepthBuffer() == true, RequiresGlobalDistanceField() == false), eliminating
//              HeavyRain GlobalDistanceFieldUpdate waste while preserving 20,000-particle rain &
//              SceneDepth micro-splash projection.
//   - P1.4-A3: Monza TerrainCollision applies the safety corridor filter aligned with Spa/Suzuka,
//              keeping 100% barrier-enclosed & >= 25 m outer margin coverage while compacting the
//              7.04 km x 7.04 km Parco di Monza woodland collision mesh.
//   - P1.4-A4: TourMenuPrewarmer removes retired M_TourRainSquallSheets / M_TourRainSplashMist and
//              queues Live Circuit Wave 1A assets (M_MarshalLED_Dynamic, SM_ArchKit_FIA_WindsockCone,
//              SM_ArchKit_FIA_WindsockMast).

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourWeatherSubsystem.h"
#include "../Menu/TourMenuModel.h"
#include "../Mode/TourMenuPrewarmer.h"
#include "../TourSettings.h"
#include "../Track/MonzaCircuitBuilder.h"
#include "../Track/TourTrackRegistry.h"

#include "Engine/StaticMesh.h"
#include "Materials/MaterialInterface.h"
#include "NiagaraDataInterface.h"
#include "NiagaraDataInterfaceCollisionQuery.h"
#include "NiagaraEmitter.h"
#include "NiagaraScript.h"
#include "NiagaraSystem.h"

#if WITH_EDITOR
#include "NiagaraGraph.h"
#include "NiagaraNodeCustomHlsl.h"
#include "NiagaraScriptSource.h"
#endif

namespace TourPerf14Guardrails
{
	inline constexpr int32 LegacyMonzaTerrainCollisionTris = 96800; // 220 * 220 * 2 full 7.04 km grid
	inline constexpr int32 MaxCompactedMonzaTerrainTris    = 35000; // Corridor-filtered 8 m near / 32 m far budget
	inline constexpr double RequiredOuterWallMarginCm      = 2500.0; // >= 25 m beyond outermost barrier
	inline constexpr double MaxAllowedVertexCorridorCm     = 22000.0; // Strict corridor bound (vs 3520 m park)

	static bool PointInTriangle2D(const FVector2D& P, const FVector2D& A, const FVector2D& B, const FVector2D& C)
	{
		const double D1 = (P.X - B.X) * (A.Y - B.Y) - (A.X - B.X) * (P.Y - B.Y);
		const double D2 = (P.X - C.X) * (B.Y - C.Y) - (B.X - C.X) * (P.Y - C.Y);
		const double D3 = (P.X - A.X) * (C.Y - A.Y) - (C.X - A.X) * (P.Y - A.Y);
		const bool bHasNeg = (D1 < -1e-3) || (D2 < -1e-3) || (D3 < -1e-3);
		const bool bHasPos = (D1 > 1e-3)  || (D2 > 1e-3)  || (D3 > 1e-3);
		return !(bHasNeg && bHasPos);
	}
} // namespace TourPerf14Guardrails

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPerf14GuardrailTest, "UnrealTour.Perf14.Guardrails",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPerf14GuardrailTest::RunTest(const FString&)
{
	using namespace TourPerf14Guardrails;

	// =========================================================================
	// 1. P1.4-A1: NS_TourRainGPU Zero-GlobalDistanceField & GBuffer DI Contract
	// =========================================================================
	{
		UClass* GBufferDIClass = LoadClass<UNiagaraDataInterface>(nullptr, TEXT("/Script/Niagara.NiagaraDataInterfaceGBuffer"));
		TestNotNull(TEXT("P1.4-A1: UNiagaraDataInterfaceGBuffer class resolves cleanly"), GBufferDIClass);

		UNiagaraSystem* RainSys = LoadObject<UNiagaraSystem>(nullptr, TourWeather::Constants::RainNiagaraSystemPath);
		if (TestNotNull(TEXT("P1.4-A1: NS_TourRainGPU.uasset loads cleanly"), RainSys))
		{
			TestEqual(TEXT("P1.4-A1: NS_TourRainGPU retains all 4 GPU emitters"), RainSys->GetNumEmitters(), 4);

			bool bAnyUsesGlobalDistanceField = false;
			bool bAnyUsesCollisionQueryDI = false;
			int32 EmittersWithGBufferDepthDI = 0;

			for (const FNiagaraEmitterHandle& Handle : RainSys->GetEmitterHandles())
			{
				const FVersionedNiagaraEmitterData* Data = Handle.GetEmitterData();
				if (!TestNotNull(FString::Printf(TEXT("P1.4-A1: Emitter %s has valid data"), *Handle.GetName().ToString()), Data))
				{
					continue;
				}
				TestEqual(FString::Printf(TEXT("P1.4-A1: Emitter %s runs on GPUComputeSim"), *Handle.GetName().ToString()),
					int32(Data->SimTarget), int32(ENiagaraSimTarget::GPUComputeSim));

				bool bEmitterHasGBuffer = false;
				TArray<UNiagaraScript*> MutScripts;
				Data->GetScripts(MutScripts, false);
				TArray<const UNiagaraScript*> Scripts;
				Scripts.Reserve(MutScripts.Num() + 1);
				for (UNiagaraScript* S : MutScripts)
				{
					if (S) Scripts.AddUnique(S);
				}
				if (const UNiagaraScript* GpuScript = Data->GetGPUComputeScript())
				{
					Scripts.AddUnique(GpuScript);
				}

				for (const UNiagaraScript* Script : Scripts)
				{
					if (!Script) continue;

					for (const FNiagaraScriptUObjectCompileInfo& ObjInfo : Script->GetCachedDefaultUObjects())
					{
						if (const UNiagaraDataInterface* DI = Cast<UNiagaraDataInterface>(ObjInfo.Object))
						{
							if (DI->IsA<UNiagaraDataInterfaceCollisionQuery>())
							{
								bAnyUsesCollisionQueryDI = true;
							}
							if (DI->RequiresGlobalDistanceField())
							{
								bAnyUsesGlobalDistanceField = true;
							}
							if (GBufferDIClass && DI->IsA(GBufferDIClass))
							{
								TestTrue(TEXT("P1.4-A1: GBuffer DI requires depth buffer"), DI->RequiresDepthBuffer());
								TestFalse(TEXT("P1.4-A1: GBuffer DI does NOT require GlobalDistanceField"), DI->RequiresGlobalDistanceField());
								bEmitterHasGBuffer = true;
							}
						}
					}

					for (const FNiagaraScriptDataInterfaceCompileInfo& DiInfo : Script->GetVMExecutableData().DataInterfaceInfo)
					{
						if (DiInfo.Type.GetClass() == UNiagaraDataInterfaceCollisionQuery::StaticClass())
						{
							bAnyUsesCollisionQueryDI = true;
						}
						if (GBufferDIClass && DiInfo.Type.GetClass() == GBufferDIClass)
						{
							bEmitterHasGBuffer = true;
						}
						if (const UClass* DiClass = DiInfo.Type.GetClass())
						{
							if (const UNiagaraDataInterface* Cdo = Cast<UNiagaraDataInterface>(DiClass->GetDefaultObject()))
							{
								if (Cdo->RequiresGlobalDistanceField())
								{
									bAnyUsesGlobalDistanceField = true;
								}
							}
						}
					}
				}

				if (bEmitterHasGBuffer)
				{
					++EmittersWithGBufferDepthDI;
				}
			}

			TestFalse(TEXT("P1.4-A1: NS_TourRainGPU contains ZERO UNiagaraDataInterfaceCollisionQuery bindings"),
				bAnyUsesCollisionQueryDI);
			TestFalse(TEXT("P1.4-A1: NS_TourRainGPU UsesGlobalDistanceField() == false across all GPU scripts"),
				bAnyUsesGlobalDistanceField);
			TestEqual(TEXT("P1.4-A1: All 3 depth-colliding emitters (NearBokeh, MidRain, MicroSplashes) bind UNiagaraDataInterfaceGBuffer"),
				EmittersWithGBufferDepthDI, 3);
		}

#if WITH_EDITOR
		// Verify the 3 depth-query Niagara module scripts on disk call GBuffer.DecodeDepth / DecodeWorldNormal
		// and contain zero CollisionQuery.QuerySceneDepthGPU calls.
		struct FExpectedModuleSpec
		{
			const TCHAR* Path;
			bool bNeedsWorldNormal;
		};
		const FExpectedModuleSpec DepthModules[] = {
			{ TEXT("/Game/UnrealTour/VFX/NMS_TourRainNearUpdate.NMS_TourRainNearUpdate"), false },
			{ TEXT("/Game/UnrealTour/VFX/NMS_TourRainMidUpdate.NMS_TourRainMidUpdate"), false },
			{ TEXT("/Game/UnrealTour/VFX/NMS_TourRainSplashSpawn.NMS_TourRainSplashSpawn"), true },
		};
		for (const FExpectedModuleSpec& ModSpec : DepthModules)
		{
			UNiagaraScript* ModScript = LoadObject<UNiagaraScript>(nullptr, ModSpec.Path);
			if (!TestNotNull(FString::Printf(TEXT("P1.4-A1: Module script loads: %s"), ModSpec.Path), ModScript))
			{
				continue;
			}
			UNiagaraScriptSource* Src = Cast<UNiagaraScriptSource>(ModScript->GetLatestSource());
			UNiagaraGraph* Graph = Src ? Src->NodeGraph : nullptr;
			bool bFoundDecodeDepth = false;
			bool bFoundDecodeNormal = false;
			bool bFoundLegacyCollisionQuery = false;
			if (Graph)
			{
				for (UEdGraphNode* Node : Graph->Nodes)
				{
					if (UNiagaraNodeCustomHlsl* HlslNode = Cast<UNiagaraNodeCustomHlsl>(Node))
					{
						if (FStrProperty* HlslProp = FindFProperty<FStrProperty>(UNiagaraNodeCustomHlsl::StaticClass(), TEXT("CustomHlsl")))
						{
							const FString Code = HlslProp->GetPropertyValue_InContainer(HlslNode);
							if (Code.Contains(TEXT("GBuffer.DecodeDepth("))) bFoundDecodeDepth = true;
							if (Code.Contains(TEXT("GBuffer.DecodeWorldNormal("))) bFoundDecodeNormal = true;
							if (Code.Contains(TEXT("CollisionQuery"))) bFoundLegacyCollisionQuery = true;
						}
					}
				}
			}
			TestTrue(FString::Printf(TEXT("P1.4-A1: %s uses GBuffer.DecodeDepth"), ModSpec.Path), bFoundDecodeDepth);
			if (ModSpec.bNeedsWorldNormal)
			{
				TestTrue(FString::Printf(TEXT("P1.4-A1: %s uses GBuffer.DecodeWorldNormal for micro-splash surface projection"), ModSpec.Path),
					bFoundDecodeNormal);
			}
			TestFalse(FString::Printf(TEXT("P1.4-A1: %s removed legacy CollisionQuery reference"), ModSpec.Path),
				bFoundLegacyCollisionQuery);
		}
#endif
	}

	// =========================================================================
	// 2. P1.4-A3: Monza TerrainCollision Corridor Filter & Safety Margin
	// =========================================================================
	{
		const TSharedRef<const TourCircuit::FTourCircuitSurvey> MonzaSurvey =
			TourTrackRegistry::GetSurvey(TourTrackRegistry::ETourCircuitId::MonzaGP);
		TourCircuit::FMonzaBuildGeometry Geo;
		TourCircuit::BuildMonzaGeometry(*MonzaSurvey, Geo, nullptr, nullptr, /*bBuildVisualTerrain=*/false);

		const int32 NumVerts = Geo.TerrainCollision.Points.Num();
		const int32 NumTris = Geo.TerrainCollision.Indices.Num() / 3;
		TestTrue(FString::Printf(TEXT("P1.4-A3: Monza TerrainCollision non-empty (verts=%d, tris=%d)"), NumVerts, NumTris),
			NumVerts > 500 && NumTris > 500);
		TestTrue(FString::Printf(TEXT("P1.4-A3: Monza TerrainCollision compacted from %d to %d tris (<= %d)"),
			LegacyMonzaTerrainCollisionTris, NumTris, MaxCompactedMonzaTerrainTris),
			NumTris <= MaxCompactedMonzaTerrainTris);

		// Verify every emitted TerrainCollision vertex lies inside the Monza safety corridor
		double MaxVertDistCm = 0.0;
		const int32 N = MonzaSurvey->NumSamples();
		for (const FVector& Pt : Geo.TerrainCollision.Points)
		{
			double BestD2 = TNumericLimits<double>::Max();
			for (int32 I = 0; I < N; I += 4)
			{
				const FVector& C = MonzaSurvey->Line[I];
				const double D2 = FMath::Square(Pt.X - C.X) + FMath::Square(Pt.Y - C.Y);
				if (D2 < BestD2) BestD2 = D2;
			}
			MaxVertDistCm = FMath::Max(MaxVertDistCm, FMath::Sqrt(BestD2));
		}
		TestTrue(FString::Printf(TEXT("P1.4-A3: Max TerrainCollision vertex distance %.1f m <= %.1f m corridor cap"),
			MaxVertDistCm * 0.01, MaxAllowedVertexCorridorCm * 0.01),
			MaxVertDistCm <= MaxAllowedVertexCorridorCm);

		// Build a coarse 2D spatial index over TerrainCollision triangles to verify 100% coverage
		// across centerline, both barriers, and +25 m outside both barriers around the entire 5.793 km loop.
		constexpr double BucketCm = 3200.0;
		TMap<FIntPoint, TArray<int32>> TriBuckets;
		for (int32 T = 0; T < NumTris; ++T)
		{
			const FVector& A = Geo.TerrainCollision.Points[Geo.TerrainCollision.Indices[T * 3 + 0]];
			const FVector& B = Geo.TerrainCollision.Points[Geo.TerrainCollision.Indices[T * 3 + 1]];
			const FVector& C = Geo.TerrainCollision.Points[Geo.TerrainCollision.Indices[T * 3 + 2]];
			const int32 MinBx = FMath::FloorToInt32(FMath::Min3(A.X, B.X, C.X) / BucketCm);
			const int32 MaxBx = FMath::FloorToInt32(FMath::Max3(A.X, B.X, C.X) / BucketCm);
			const int32 MinBy = FMath::FloorToInt32(FMath::Min3(A.Y, B.Y, C.Y) / BucketCm);
			const int32 MaxBy = FMath::FloorToInt32(FMath::Max3(A.Y, B.Y, C.Y) / BucketCm);
			for (int32 By = MinBy; By <= MaxBy; ++By)
			{
				for (int32 Bx = MinBx; Bx <= MaxBx; ++Bx)
				{
					TriBuckets.FindOrAdd(FIntPoint(Bx, By)).Add(T);
				}
			}
		}

		auto IsPointCovered = [&](const FVector2D& P) -> bool
		{
			const FIntPoint Key(FMath::FloorToInt32(P.X / BucketCm), FMath::FloorToInt32(P.Y / BucketCm));
			const TArray<int32>* Tris = TriBuckets.Find(Key);
			if (!Tris) return false;
			for (int32 T : *Tris)
			{
				const FVector& A = Geo.TerrainCollision.Points[Geo.TerrainCollision.Indices[T * 3 + 0]];
				const FVector& B = Geo.TerrainCollision.Points[Geo.TerrainCollision.Indices[T * 3 + 1]];
				const FVector& C = Geo.TerrainCollision.Points[Geo.TerrainCollision.Indices[T * 3 + 2]];
				if (PointInTriangle2D(P, FVector2D(A.X, A.Y), FVector2D(B.X, B.Y), FVector2D(C.X, C.Y)))
				{
					return true;
				}
			}
			return false;
		};

		int32 MissingProbes = 0;
		for (int32 I = 0; I < N; I += 10)
		{
			const FVector Base = MonzaSurvey->At(I);
			const FVector Fwd = MonzaSurvey->Along2D(I);
			const FVector Right(-Fwd.Y, Fwd.X, 0.0);
			const double LeftWall = MonzaSurvey->Wall(I, 0);
			const double RightWall = MonzaSurvey->Wall(I, 1);

			const double LatProbes[] = {
				0.0,
				-LeftWall,
				RightWall,
				-(LeftWall + RequiredOuterWallMarginCm),
				+(RightWall + RequiredOuterWallMarginCm),
			};
			for (double Lat : LatProbes)
			{
				const FVector2D Probe(Base.X + Right.X * Lat, Base.Y + Right.Y * Lat);
				if (!IsPointCovered(Probe))
				{
					++MissingProbes;
				}
			}
		}
		TestEqual(TEXT("P1.4-A3: 100% of Monza centerline, barrier, and +25 m outer margin probes covered by TerrainCollision"),
			MissingProbes, 0);
	}

	// =========================================================================
	// 3. P1.4-A4: Prewarmer Hygiene & Live Circuit Wave 1A Prewarm Queue
	// =========================================================================
	{
		FTourMenuPrewarmer Prewarmer;
		TourMenu::FMenuState Menu;
		TourSettings::FTourSettings Settings;
		TourSettings::ResetToDefaults(Settings);
		Prewarmer.Tick(Menu, Settings, 0.012f);

		TestFalse(TEXT("P1.4-A4: Retired M_TourRainSquallSheets removed from prewarm queue"),
			Prewarmer.IsAssetQueuedForTest(TEXT("/Game/Rendering/M_TourRainSquallSheets.M_TourRainSquallSheets")));
		TestFalse(TEXT("P1.4-A4: Retired M_TourRainSplashMist removed from prewarm queue"),
			Prewarmer.IsAssetQueuedForTest(TEXT("/Game/Rendering/M_TourRainSplashMist.M_TourRainSplashMist")));

		const TCHAR* LiveCircuitAssets[] = {
			TEXT("/Game/Track/ArchKit/Materials/M_MarshalLED_Dynamic.M_MarshalLED_Dynamic"),
			TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_WindsockCone.SM_ArchKit_FIA_WindsockCone"),
			TEXT("/Game/Track/ArchKit/Meshes/SM_ArchKit_FIA_WindsockMast.SM_ArchKit_FIA_WindsockMast"),
		};
		for (const TCHAR* AssetPath : LiveCircuitAssets)
		{
			TestTrue(FString::Printf(TEXT("P1.4-A4: TourMenuPrewarmer queues Live Circuit asset %s"), AssetPath),
				Prewarmer.IsAssetQueuedForTest(AssetPath));
			TestNotNull(FString::Printf(TEXT("P1.4-A4: Live Circuit asset loads cleanly: %s"), AssetPath),
				LoadObject<UObject>(nullptr, AssetPath));
		}

		Prewarmer.Reset();
	}

	return !HasAnyErrors();
}

#endif
