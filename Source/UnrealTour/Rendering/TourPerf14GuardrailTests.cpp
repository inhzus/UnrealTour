// TourPerf14GuardrailTests.cpp — Items 530 & 531 (Performance 1.4A + 1.4B Guardrails)
//
// Dedicated regression & contract guardrails for Performance 1.4A + 1.4B:
//   - P1.4-A1: NS_TourRainGPU migrates GPU SceneDepth collision from UNiagaraDataInterfaceCollisionQuery
//              (which hardcodes RequiresGlobalDistanceField() == true) to UNiagaraDataInterfaceGBuffer
//              (RequiresDepthBuffer() == true, RequiresGlobalDistanceField() == false), eliminating
//              HeavyRain GlobalDistanceFieldUpdate waste while preserving 20,000-particle rain &
//              SceneDepth micro-splash projection.
//   - P1.4-A2: Wet-road Basepass static puddle noise & capillary micro-wave LUT baking
//              (T_WetRoad_PuddleCapillaryLUT 256x256 linear uncompressed RGBA8, NeverStream)
//              replaces per-pixel runtime PuddleHashNoise (20 hashes + 3 trig) & 10-trig capillary
//              waves in all 7 road/kerb materials across all 4 circuits, converges mid-range Layer B
//              rain ripples (10->18 m) while preserving Wave 1 non-grid Poisson T_RainRipple_4Ch and
//              Track 2.0-C 2K CC0 PBR textures intact.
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
#include "Engine/Texture2D.h"
#include "Materials/Material.h"
#include "Materials/MaterialExpressionCustom.h"
#include "Materials/MaterialExpressionTextureSample.h"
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

	// P1.4-A2 wet-road LUT & Track 2.0-C 2K CC0 PBR asset contracts
	inline constexpr int32 ExpectedWetRoadLutDimension     = 256;
	inline constexpr int32 ExpectedTrack20cCc0Dimension    = 2048;
	inline constexpr const TCHAR* WetRoadLutPath           = TEXT("/Game/Track/PBR/T_WetRoad_PuddleCapillaryLUT.T_WetRoad_PuddleCapillaryLUT");
	inline constexpr const TCHAR* RainRipple4ChPath        = TEXT("/Game/UnrealTour/VFX/T_RainRipple_4Ch.T_RainRipple_4Ch");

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

	// =========================================================================
	// 4. P1.4-A2: Wet-Road Basepass LUT, Layer B Convergence & Track 2.0-C Parity
	// =========================================================================
	{
		UTexture2D* WetLut = LoadObject<UTexture2D>(nullptr, WetRoadLutPath);
		if (TestNotNull(TEXT("P1.4-A2: T_WetRoad_PuddleCapillaryLUT.uasset loads cleanly"), WetLut))
		{
			const FIntPoint Sz = (WetLut->GetSizeX() > 0 && WetLut->GetSizeY() > 0)
				? FIntPoint(WetLut->GetSizeX(), WetLut->GetSizeY())
				: WetLut->GetImportedSize();
			TestEqual(TEXT("P1.4-A2: T_WetRoad_PuddleCapillaryLUT width == 256"), Sz.X, ExpectedWetRoadLutDimension);
			TestEqual(TEXT("P1.4-A2: T_WetRoad_PuddleCapillaryLUT height == 256"), Sz.Y, ExpectedWetRoadLutDimension);
			TestFalse(TEXT("P1.4-A2: T_WetRoad_PuddleCapillaryLUT is linear (SRGB == false)"), WetLut->SRGB != 0);
			TestEqual(TEXT("P1.4-A2: T_WetRoad_PuddleCapillaryLUT uses uncompressed RGBA8 (TC_VectorDisplacementmap)"),
				int32(WetLut->CompressionSettings.GetValue()), int32(TC_VectorDisplacementmap));
			TestEqual(TEXT("P1.4-A2: T_WetRoad_PuddleCapillaryLUT AddressX == TA_Wrap"),
				int32(WetLut->AddressX.GetValue()), int32(TA_Wrap));
			TestEqual(TEXT("P1.4-A2: T_WetRoad_PuddleCapillaryLUT AddressY == TA_Wrap"),
				int32(WetLut->AddressY.GetValue()), int32(TA_Wrap));
			TestTrue(TEXT("P1.4-A2: T_WetRoad_PuddleCapillaryLUT NeverStream == true"), WetLut->NeverStream != 0);
		}

		UTexture2D* ExpectedRippleTex = LoadObject<UTexture2D>(nullptr, RainRipple4ChPath);
		TestNotNull(TEXT("P1.4-A2: Wave 1 non-grid Poisson T_RainRipple_4Ch loads cleanly"), ExpectedRippleTex);

		// Verify Track 2.0-C 2K CC0 PBR textures remain 100% intact.
		const TCHAR* Cc0Textures[] = {
			TEXT("/Game/Track/PBR/T_PBR_AsphaltCoarse_Base.T_PBR_AsphaltCoarse_Base"),
			TEXT("/Game/Track/PBR/T_PBR_AsphaltRace_Base.T_PBR_AsphaltRace_Base"),
			TEXT("/Game/Track/PBR/T_PBR_GravelAngular_Base.T_PBR_GravelAngular_Base"),
			TEXT("/Game/Track/PBR/T_PBR_GravelSilverstone_Base.T_PBR_GravelSilverstone_Base"),
		};
		for (const TCHAR* TexPath : Cc0Textures)
		{
			UTexture2D* Cc0Tex = LoadObject<UTexture2D>(nullptr, TexPath);
			if (TestNotNull(FString::Printf(TEXT("P1.4-A2: Track 2.0-C 2K CC0 texture loads: %s"), TexPath), Cc0Tex))
			{
				const FIntPoint Sz = (Cc0Tex->GetSizeX() > 0 && Cc0Tex->GetSizeY() > 0)
					? FIntPoint(Cc0Tex->GetSizeX(), Cc0Tex->GetSizeY())
					: Cc0Tex->GetImportedSize();
				TestEqual(FString::Printf(TEXT("P1.4-A2: %s preserves 2048 width"), TexPath), Sz.X, ExpectedTrack20cCc0Dimension);
				TestEqual(FString::Printf(TEXT("P1.4-A2: %s preserves 2048 height"), TexPath), Sz.Y, ExpectedTrack20cCc0Dimension);
			}
		}

		// Verify all 7 re-baked 4-circuit road & kerb materials bind T_WetRoad_PuddleCapillaryLUT,
		// preserve T_RainRipple_4Ch, eliminate runtime PuddleHashNoise / 10-trig capillary loops,
		// and converge Layer B ripples over 14-24 m.
		struct FWetRoadMatSpec
		{
			const TCHAR* Path;
			const TCHAR* ExpectedCc0AsphaltBase; // nullptr for kerbs
		};
		const FWetRoadMatSpec WetRoadMats[] = {
			{ TEXT("/Game/Track/M_Circuit.M_Circuit"), TEXT("T_PBR_AsphaltCoarse_Base") },
			{ TEXT("/Game/Track/Spa/Materials/M_SpaAsphalt.M_SpaAsphalt"), TEXT("T_PBR_AsphaltCoarse_Base") },
			{ TEXT("/Game/Track/Spa/Materials/M_SpaKerb.M_SpaKerb"), nullptr },
			{ TEXT("/Game/Track/Suzuka/Materials/M_SuzukaAsphalt.M_SuzukaAsphalt"), TEXT("T_PBR_AsphaltRace_Base") },
			{ TEXT("/Game/Track/Suzuka/Materials/M_SuzukaKerb.M_SuzukaKerb"), nullptr },
			{ TEXT("/Game/Track/Monza/Materials/M_MonzaAsphalt.M_MonzaAsphalt"), TEXT("T_PBR_AsphaltRace_Base") },
			{ TEXT("/Game/Track/Monza/Materials/M_MonzaKerb.M_MonzaKerb"), nullptr },
		};

		for (const FWetRoadMatSpec& Spec : WetRoadMats)
		{
			UMaterial* Mat = LoadObject<UMaterial>(nullptr, Spec.Path);
			if (!TestNotNull(FString::Printf(TEXT("P1.4-A2: Wet-road material loads: %s"), Spec.Path), Mat))
			{
				continue;
			}

			UTexture* BoundWetLut = nullptr;
			const bool bHasWetLut = Mat->GetTextureParameterDefaultValue(
				FHashedMaterialParameterInfo(TEXT("WetRoadPuddleCapLUT")), BoundWetLut);
			TestTrue(FString::Printf(TEXT("P1.4-A2: %s binds WetRoadPuddleCapLUT to T_WetRoad_PuddleCapillaryLUT"), Spec.Path),
				bHasWetLut && BoundWetLut == WetLut);

			UTexture* BoundRipple = nullptr;
			const bool bHasRipple = Mat->GetTextureParameterDefaultValue(
				FHashedMaterialParameterInfo(TEXT("RainRipple4ChTex")), BoundRipple);
			TestTrue(FString::Printf(TEXT("P1.4-A2: %s preserves RainRipple4ChTex binding to T_RainRipple_4Ch"), Spec.Path),
				bHasRipple && BoundRipple == ExpectedRippleTex);

			bool bHasWetLutSample = false;
			bool bHasCapillaryLutSample = false;
			bool bHasLayerBConvergence = false;
			bool bHasLegacyPuddleHash = false;
			bool bHasLegacyPuddleMacroTrig = false;
			bool bHasLegacyCapillaryTrig = false;
			bool bHasExpectedCc0Asphalt = (Spec.ExpectedCc0AsphaltBase == nullptr);

			for (const UMaterialExpression* Expr : Mat->GetExpressions())
			{
				if (const UMaterialExpressionCustom* Custom = Cast<UMaterialExpressionCustom>(Expr))
				{
					if (Custom->Code.Contains(TEXT("Texture2DSampleLevel(WetLut, WetLutSampler, uv1")))
					{
						bHasWetLutSample = true;
					}
					if (Custom->Code.Contains(TEXT("Texture2DSampleLevel(WetLut, WetLutSampler, capUV")))
					{
						bHasCapillaryLutSample = true;
					}
					if (Custom->Code.Contains(TEXT("float layerBFade = 1.0 - smoothstep(1000.0, 1800.0, camDistCm)")))
					{
						bHasLayerBConvergence = true;
					}
					if (Custom->Code.Contains(TEXT("struct PuddleHashNoise")))
					{
						bHasLegacyPuddleHash = true;
					}
					if (Custom->Code.Contains(TEXT("sin(WPos.x *")))
					{
						bHasLegacyPuddleMacroTrig = true;
					}
					if (Custom->Code.Contains(TEXT("float warp1 = sin(adv.y")))
					{
						bHasLegacyCapillaryTrig = true;
					}
				}
				if (Spec.ExpectedCc0AsphaltBase != nullptr)
				{
					if (const UMaterialExpressionTextureSample* TexExpr = Cast<UMaterialExpressionTextureSample>(Expr))
					{
						if (TexExpr->Texture && TexExpr->Texture->GetName() == Spec.ExpectedCc0AsphaltBase)
						{
							bHasExpectedCc0Asphalt = true;
						}
					}
				}
			}

			TestTrue(FString::Printf(TEXT("P1.4-A2: %s samples T_WetRoad_PuddleCapillaryLUT for organic puddle noise"), Spec.Path),
				bHasWetLutSample);
			TestTrue(FString::Printf(TEXT("P1.4-A2: %s samples T_WetRoad_PuddleCapillaryLUT for capillary micro-waves"), Spec.Path),
				bHasCapillaryLutSample);
			TestTrue(FString::Printf(TEXT("P1.4-A2: %s converges Layer B rain ripples over 10-18 m"), Spec.Path),
				bHasLayerBConvergence);
			TestFalse(FString::Printf(TEXT("P1.4-A2: %s eliminates runtime PuddleHashNoise in compiled HLSL"), Spec.Path),
				bHasLegacyPuddleHash);
			TestFalse(FString::Printf(TEXT("P1.4-A2: %s eliminates runtime macro puddle sin(WPos.x) in compiled HLSL"), Spec.Path),
				bHasLegacyPuddleMacroTrig);
			TestFalse(FString::Printf(TEXT("P1.4-A2: %s eliminates legacy 10-trig capillary loop in compiled HLSL"), Spec.Path),
				bHasLegacyCapillaryTrig);
			if (Spec.ExpectedCc0AsphaltBase != nullptr)
			{
				TestTrue(FString::Printf(TEXT("P1.4-A2: %s preserves Track 2.0-C 2K CC0 %s"), Spec.Path, Spec.ExpectedCc0AsphaltBase),
					bHasExpectedCc0Asphalt);
			}
		}
	}

	return !HasAnyErrors();
}

#endif
