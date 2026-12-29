// TourVehicleLodTests.cpp — Item 554 Option A Regression Guardrails
//
// Guards all 5 GT3 shell StaticMesh LOD chains (exterior-only LOD2/LOD3, non-Nanite,
// silhouette/texture/shading QEM protection, minimum triangle floors) and FOV-normalized
// detail distance / raw-distance HWRT TLAS gating in ATourCarBody.

#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "Engine/StaticMesh.h"
#include "StaticMeshResources.h"
#include "TourCarBody.h"

#include <limits>

namespace TourVehicleLodGuardrails
{
	inline constexpr int32 ExpectedGt3ShellLodCount = 4;
	inline constexpr int32 MinGt3ShellLod2Triangles = 35000;
	inline constexpr int32 MinGt3ShellLod3Triangles = 18000;
	inline constexpr double FovTestRawDistCm = 10000.0; // 100 m
} // namespace TourVehicleLodGuardrails

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourVehicleLodQualityTest, "UnrealTour.Vehicle.LodQuality",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourVehicleLodQualityTest::RunTest(const FString&)
{
	using namespace TourVehicleLodGuardrails;

	// 1. All 5 GT3 shell StaticMesh assets: non-Nanite, 4 LODs, exterior-only LOD2/LOD3,
	//    protected QEM importance flags, and minimum triangle floors preventing triangle collapse.
	const TCHAR* Gt3ShellPaths[] = {
		TEXT("/Game/Vehicle/GT3/SM_GT3_Shell.SM_GT3_Shell"),
		TEXT("/Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_Shell.SM_Porsche992GT3R_Shell"),
		TEXT("/Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_Shell.SM_MercedesAmgGT3Evo_Shell"),
		TEXT("/Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_Shell.SM_BmwM4GT3_Shell"),
		TEXT("/Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_Shell.SM_McLaren720SGT3_Shell"),
	};

	for (const TCHAR* ShellPath : Gt3ShellPaths)
	{
		UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, ShellPath);
		if (!TestNotNull(FString::Printf(TEXT("Item 554: Load %s"), ShellPath), Mesh))
		{
			continue;
		}

		const FString Name = Mesh->GetName();
		TestFalse(FString::Printf(TEXT("Item 554: %s keeps Nanite disabled"), *Name), Mesh->IsNaniteEnabled());
		TestEqual(FString::Printf(TEXT("Item 554: %s has exactly 4 LODs"), *Name),
			Mesh->GetNumLODs(), ExpectedGt3ShellLodCount);

		const TArray<FStaticMaterial>& StaticMats = Mesh->GetStaticMaterials();
		const int32 BodySlotIdx = Mesh->GetMaterialIndex(FName(TEXT("BODY")));
		const int32 InteriorSlotIdx = Mesh->GetMaterialIndex(FName(TEXT("INTERIOR")));
		const int32 InsideSlotIdx = Mesh->GetMaterialIndex(FName(TEXT("INSIDE")));
		const int32 MirrorSlotIdx = Mesh->GetMaterialIndex(FName(TEXT("MIRROR")));
		TestTrue(FString::Printf(TEXT("Item 554: %s defines BODY material slot"), *Name), BodySlotIdx != INDEX_NONE);

		const FStaticMeshRenderData* RenderData = Mesh->GetRenderData();
		if (TestNotNull(FString::Printf(TEXT("Item 554: %s has valid RenderData"), *Name), RenderData)
			&& RenderData->LODResources.Num() >= ExpectedGt3ShellLodCount)
		{
			const int32 Lod2Tris = RenderData->LODResources[2].GetNumTriangles();
			const int32 Lod3Tris = RenderData->LODResources[3].GetNumTriangles();
			TestTrue(FString::Printf(TEXT("Item 554: %s LOD2 tris (%d) >= %d"), *Name, Lod2Tris, MinGt3ShellLod2Triangles),
				Lod2Tris >= MinGt3ShellLod2Triangles);
			TestTrue(FString::Printf(TEXT("Item 554: %s LOD3 tris (%d) >= %d"), *Name, Lod3Tris, MinGt3ShellLod3Triangles),
				Lod3Tris >= MinGt3ShellLod3Triangles);

			for (int32 LodIdx = 0; LodIdx < ExpectedGt3ShellLodCount; ++LodIdx)
			{
				bool bHasBody = false;
				bool bHasMirror = false;
				bool bHasInteriorLeak = false;
				for (const FStaticMeshSection& Sec : RenderData->LODResources[LodIdx].Sections)
				{
					if (Sec.NumTriangles == 0) continue;
					if (Sec.MaterialIndex == BodySlotIdx) bHasBody = true;
					if (MirrorSlotIdx != INDEX_NONE && Sec.MaterialIndex == MirrorSlotIdx) bHasMirror = true;
					if (LodIdx >= 2 && (Sec.MaterialIndex == InteriorSlotIdx || Sec.MaterialIndex == InsideSlotIdx))
					{
						bHasInteriorLeak = true;
					}
				}
				TestTrue(FString::Printf(TEXT("Item 554: %s LOD%d retains BODY section"), *Name, LodIdx), bHasBody);
				if (LodIdx <= 1 && MirrorSlotIdx != INDEX_NONE)
				{
					TestTrue(FString::Printf(TEXT("Item 554: %s LOD%d retains MIRROR section"), *Name, LodIdx), bHasMirror);
				}
				if (LodIdx >= 2)
				{
					TestFalse(FString::Printf(TEXT("Item 554: %s LOD%d strips hidden INTERIOR/INSIDE"), *Name, LodIdx),
						bHasInteriorLeak);
				}
			}
		}

#if WITH_EDITOR
		if (Mesh->GetNumSourceModels() >= ExpectedGt3ShellLodCount)
		{
			for (int32 LodIdx = 1; LodIdx < ExpectedGt3ShellLodCount; ++LodIdx)
			{
				const FMeshReductionSettings& Red = Mesh->GetSourceModel(LodIdx).ReductionSettings;
				TestTrue(FString::Printf(TEXT("Item 554: %s LOD%d SilhouetteImportance >= High"), *Name, LodIdx),
					Red.SilhouetteImportance >= EMeshFeatureImportance::High);
				TestTrue(FString::Printf(TEXT("Item 554: %s LOD%d TextureImportance >= High"), *Name, LodIdx),
					Red.TextureImportance >= EMeshFeatureImportance::High);
				TestTrue(FString::Printf(TEXT("Item 554: %s LOD%d ShadingImportance >= High"), *Name, LodIdx),
					Red.ShadingImportance >= EMeshFeatureImportance::High);
			}
		}
#endif
	}

	// 2. ATourCarBody::ComputeFovScaledDistanceCm (75 deg chase = 1.0x, 24 deg TV = 0.277x, 36 deg = 0.423x, clamps).
	{
		const double ChaseEff = ATourCarBody::ComputeFovScaledDistanceCm(FovTestRawDistCm, 75.0f);
		TestTrue(TEXT("Item 554: 75 deg chase HFOV preserves exact 1.0x distance"),
			FMath::IsNearlyEqual(ChaseEff, FovTestRawDistCm, 1.e-3));

		const double Tele24Eff = ATourCarBody::ComputeFovScaledDistanceCm(FovTestRawDistCm, 24.0f);
		const double Expected24 = FovTestRawDistCm * (FMath::Tan(FMath::DegreesToRadians(12.0)) / FMath::Tan(FMath::DegreesToRadians(37.5)));
		TestTrue(FString::Printf(TEXT("Item 554: 24 deg TV telephoto scales 100 m -> %.1f m (0.277x)"), Tele24Eff * 0.01),
			FMath::IsNearlyEqual(Tele24Eff, Expected24, 1.0) && Tele24Eff < ATourCarBody::RivalDetailEnterMidDistCm);

		const double Sweep36Eff = ATourCarBody::ComputeFovScaledDistanceCm(FovTestRawDistCm, 36.0f);
		const double Expected36 = FovTestRawDistCm * (FMath::Tan(FMath::DegreesToRadians(18.0)) / FMath::Tan(FMath::DegreesToRadians(37.5)));
		TestTrue(FString::Printf(TEXT("Item 554: 36 deg TV sweep scales 100 m -> %.1f m (0.423x)"), Sweep36Eff * 0.01),
			FMath::IsNearlyEqual(Sweep36Eff, Expected36, 1.0));

		// Clamp guardrails: extreme telephoto clamps at 0.25x, ultra-wide clamps at 1.25x.
		TestTrue(TEXT("Item 554: Extreme narrow FOV (10 deg) clamps scale to 0.25x"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeFovScaledDistanceCm(FovTestRawDistCm, 10.0f), FovTestRawDistCm * 0.25, 1.e-3));
		TestTrue(TEXT("Item 554: Ultra-wide FOV (110 deg) clamps scale to 1.25x"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeFovScaledDistanceCm(FovTestRawDistCm, 110.0f), FovTestRawDistCm * 1.25, 1.e-3));

		// Non-finite / non-positive safety.
		TestTrue(TEXT("Item 554: NaN FOV falls back to 1.0x reference chase HFOV"),
			FMath::IsNearlyEqual(ATourCarBody::ComputeFovScaledDistanceCm(FovTestRawDistCm, std::numeric_limits<float>::quiet_NaN()), FovTestRawDistCm, 1.e-3));
		TestTrue(TEXT("Item 554: Zero distance stays zero"),
			FMath::IsNearlyZero(ATourCarBody::ComputeFovScaledDistanceCm(0.0, 24.0f)));
	}

	// 3. ATourCarBody::ComputeShellRayTracingEnabled stays strictly gated on RAW world distance (>65 m off, <58 m on).
	{
		TestTrue(TEXT("Item 554: Showroom hero always keeps shell HWRT enabled at 200 m"),
			ATourCarBody::ComputeShellRayTracingEnabled(20000.0, false, true));
		TestTrue(TEXT("Item 554: Car at 64 m raw distance keeps shell HWRT enabled"),
			ATourCarBody::ComputeShellRayTracingEnabled(6400.0, true, false));
		TestFalse(TEXT("Item 554: Car at 66 m raw distance culls shell HWRT TLAS even on telephoto TV"),
			ATourCarBody::ComputeShellRayTracingEnabled(6600.0, true, false));
		TestFalse(TEXT("Item 554: Shell HWRT hysteresis stays disabled at 60 m"),
			ATourCarBody::ComputeShellRayTracingEnabled(6000.0, false, false));
		TestTrue(TEXT("Item 554: Shell HWRT restores below 58 m (57 m)"),
			ATourCarBody::ComputeShellRayTracingEnabled(5700.0, false, false));
	}

	return !HasAnyErrors();
}

#endif
