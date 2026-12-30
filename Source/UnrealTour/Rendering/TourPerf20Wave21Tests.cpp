// TourPerf20Wave21Tests.cpp — Item 532 (Performance 2.0 Wave 2.1 Guardrails)
//
// Dedicated unit & contract guardrails for Performance 2.0 Wave 2.1:
//   1. Automatic <= 8 GB VRAM tiering (DXGI dedicated VRAM classification, deterministic CLI/CVar
//      overrides, strict upper-bound scalability caps that never upgrade Low/Medium presets,
//      16 GB+ full-fidelity preservation, live CVar application & clean restore).
//   2. Showroom RenderTargetPool reclamation (SetShowroomHeroRendering(true) caps VSM MaxPhysicalPages
//      <= 2048 & TSR History <= 100% while preserving FrontLayerTranslucency reflections, 0.45 roughness
//      clamp, and Epic SPG=32 / Ultra SPG=16; SetShowroomHeroRendering(false) restores exact VRAM-tier
//      on-track scalability caps).
//   3. Native TSR Dynamic Resolution (r.DynamicRes.*) & DLSS 4.5 / Streamline config contracts
//      (CLI parsing, UserSettings.ini persistence round-trip, mutual exclusion with active DLSS,
//      TSR 100% history cap when DLSS is active, PerfOverlay tag formatting, and non-DLSS build safety).

#include "Misc/AutomationTest.h"

#if WITH_DEV_AUTOMATION_TESTS

#include "TourLookDev.h"
#include "TourPerfOverlay.h"
#include "TourVfxQuadMeshComponent.h"
#include "TourVramBudget.h"
#include "TourWeatherSubsystem.h"
#include "../HUD/TourSlateInvalidation.h"
#include "../TourSettings.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/TourCarBody.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "Input/HittestGrid.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "StaticMeshResources.h"
#include "Widgets/Layout/SBox.h"
#include "Widgets/Layout/SScaleBox.h"
#include "Widgets/SOverlay.h"
#include "Widgets/SWindow.h"
#include "../Vehicle/TourVehicleRegistry.h"

namespace TourPerf20Wave21TestHelpers
{
	struct FScopedCvarInt
	{
		IConsoleVariable* Var = nullptr;
		int32 OriginalVal = 0;
		EConsoleVariableFlags OriginalFlags = ECVF_Default;
		bool bCreatedMock = false;
		FString Name;

		FScopedCvarInt(const TCHAR* InName, int32 MockDefault)
			: Name(InName)
		{
			IConsoleManager& Console = IConsoleManager::Get();
			Var = Console.FindConsoleVariable(InName);
			if (Var)
			{
				OriginalVal = Var->GetInt();
				OriginalFlags = static_cast<EConsoleVariableFlags>(Var->GetFlags() & ECVF_SetByMask);
			}
			else
			{
				Var = Console.RegisterConsoleVariable(InName, MockDefault, TEXT("Perf20Wave21 test mock"), ECVF_Default);
				bCreatedMock = (Var != nullptr);
			}
		}

		~FScopedCvarInt()
		{
			if (!Var) return;
			if (bCreatedMock)
			{
				IConsoleManager::Get().UnregisterConsoleObject(Var, false);
			}
			else
			{
				Var->Set(OriginalVal, OriginalFlags);
			}
		}
	};

	struct FScopedCvarFloat
	{
		IConsoleVariable* Var = nullptr;
		float OriginalVal = 0.0f;
		EConsoleVariableFlags OriginalFlags = ECVF_Default;
		bool bCreatedMock = false;

		FScopedCvarFloat(const TCHAR* InName, float MockDefault)
		{
			IConsoleManager& Console = IConsoleManager::Get();
			Var = Console.FindConsoleVariable(InName);
			if (Var)
			{
				OriginalVal = Var->GetFloat();
				OriginalFlags = static_cast<EConsoleVariableFlags>(Var->GetFlags() & ECVF_SetByMask);
			}
			else
			{
				Var = Console.RegisterConsoleVariable(InName, MockDefault, TEXT("Perf20Wave21 test mock"), ECVF_Default);
				bCreatedMock = (Var != nullptr);
			}
		}

		~FScopedCvarFloat()
		{
			if (!Var) return;
			if (bCreatedMock)
			{
				IConsoleManager::Get().UnregisterConsoleObject(Var, false);
			}
			else
			{
				Var->Set(OriginalVal, OriginalFlags);
			}
		}
	};
} // namespace TourPerf20Wave21TestHelpers

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourPerf20Wave21GuardrailTest, "UnrealTour.Perf20.Wave21Guardrails",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTourPerf20Wave21GuardrailTest::RunTest(const FString&)
{
	using namespace TourVramBudget;
	using namespace TourPerf20Wave21TestHelpers;

	// =========================================================================
	// 1. Automatic <= 8 GB VRAM Tier Classification & Deterministic Overrides
	// =========================================================================
	{
		// Boundary classification
		TestEqual(TEXT("VRAM 4096 MB -> Constrained8GB"), ClassifyDedicatedVramMB(4096), ETourVramTier::Constrained8GB);
		TestEqual(TEXT("VRAM 6144 MB -> Constrained8GB"), ClassifyDedicatedVramMB(6144), ETourVramTier::Constrained8GB);
		TestEqual(TEXT("VRAM 7950 MB (8 GB card usable) -> Constrained8GB"), ClassifyDedicatedVramMB(7950), ETourVramTier::Constrained8GB);
		TestEqual(TEXT("VRAM 8192 MB -> Constrained8GB"), ClassifyDedicatedVramMB(8192), ETourVramTier::Constrained8GB);
		TestEqual(TEXT("VRAM 8704 MB (8.5 GiB ceiling) -> Constrained8GB"), ClassifyDedicatedVramMB(Constrained8GBMaxMB), ETourVramTier::Constrained8GB);
		TestEqual(TEXT("VRAM 10240 MB -> Standard12GB"), ClassifyDedicatedVramMB(10240), ETourVramTier::Standard12GB);
		TestEqual(TEXT("VRAM 12288 MB -> Standard12GB"), ClassifyDedicatedVramMB(12288), ETourVramTier::Standard12GB);
		TestEqual(TEXT("VRAM 14335 MB -> Standard12GB"), ClassifyDedicatedVramMB(Standard12GBMaxMB), ETourVramTier::Standard12GB);
		TestEqual(TEXT("VRAM 16384 MB (RTX 5070 Ti) -> High16GBPlus"), ClassifyDedicatedVramMB(16384), ETourVramTier::High16GBPlus);
		TestEqual(TEXT("VRAM 24576 MB -> High16GBPlus"), ClassifyDedicatedVramMB(24576), ETourVramTier::High16GBPlus);
		TestEqual(TEXT("VRAM 0 MB (NullRHI / unknown) -> High16GBPlus safe fallback"), ClassifyDedicatedVramMB(0), ETourVramTier::High16GBPlus);

		// Tier budgets satisfy monotonic ordering and <= 8 GB safety caps
		const FTourVramTierBudget B8 = GetBudgetForTier(ETourVramTier::Constrained8GB);
		const FTourVramTierBudget B12 = GetBudgetForTier(ETourVramTier::Standard12GB);
		const FTourVramTierBudget B16 = GetBudgetForTier(ETourVramTier::High16GBPlus);

		TestEqual(TEXT("<=8GB MaxTsrHistoryScreenPercentage == 100"), B8.MaxTsrHistoryScreenPercentage, 100);
		TestEqual(TEXT("<=8GB MaxVsmPhysicalPages == 2048"), B8.MaxVsmPhysicalPages, 2048);
		TestEqual(TEXT("<=8GB MaxLumenSurfaceCacheAtlasSize == 2048"), B8.MaxLumenSurfaceCacheAtlasSize, 2048);
		TestEqual(TEXT("<=8GB MaxStreamingPoolSizeMB == 1024"), B8.MaxStreamingPoolSizeMB, 1024);
		TestEqual(TEXT("<=8GB RenderTargetPoolMinMB == 512"), B8.RenderTargetPoolMinMB, 512);
		TestTrue(TEXT("<=8GB TargetRenderTargetPoolPeakMB <= 1550"), B8.TargetRenderTargetPoolPeakMB <= 1550);

		TestEqual(TEXT("16GB+ preserves full TSR History 150%"), B16.MaxTsrHistoryScreenPercentage, 150);
		TestEqual(TEXT("16GB+ preserves full VSM 4096 pages"), B16.MaxVsmPhysicalPages, 4096);
		TestEqual(TEXT("16GB+ preserves full Lumen SurfaceCache 4096"), B16.MaxLumenSurfaceCacheAtlasSize, 4096);
		TestEqual(TEXT("16GB+ preserves full Streaming Pool 2048 MB"), B16.MaxStreamingPoolSizeMB, 2048);

		TestTrue(TEXT("Monotonic budgets: 8GB <= 12GB <= 16GB+"),
			B8.MaxTsrHistoryScreenPercentage <= B12.MaxTsrHistoryScreenPercentage &&
			B12.MaxTsrHistoryScreenPercentage <= B16.MaxTsrHistoryScreenPercentage &&
			B8.MaxVsmPhysicalPages <= B12.MaxVsmPhysicalPages &&
			B12.MaxVsmPhysicalPages <= B16.MaxVsmPhysicalPages &&
			B8.MaxLumenSurfaceCacheAtlasSize <= B12.MaxLumenSurfaceCacheAtlasSize &&
			B12.MaxLumenSurfaceCacheAtlasSize <= B16.MaxLumenSurfaceCacheAtlasSize &&
			B8.MaxStreamingPoolSizeMB <= B12.MaxStreamingPoolSizeMB &&
			B12.MaxStreamingPoolSizeMB <= B16.MaxStreamingPoolSizeMB &&
			B8.RenderTargetPoolMinMB <= B12.RenderTargetPoolMinMB &&
			B12.RenderTargetPoolMinMB <= B16.RenderTargetPoolMinMB);

		// CLI & CVar deterministic override precedence
		const FTourVramProbeResult Auto16 = ResolveVramProfile(TEXT(""), 16303, 15227, TEXT("RTX 5070 Ti"));
		TestEqual(TEXT("Auto 16303 MB -> High16GBPlus"), Auto16.ResolvedTier, ETourVramTier::High16GBPlus);
		TestFalse(TEXT("Auto detection reports bOverrideActive == false"), Auto16.bOverrideActive);

		const FTourVramProbeResult CliMb8 = ResolveVramProfile(TEXT("-TourVramBudgetMB=8192"), 16303, 15227, TEXT("RTX 5070 Ti"));
		TestEqual(TEXT("CLI -TourVramBudgetMB=8192 overrides 16 GB GPU to Constrained8GB"), CliMb8.ResolvedTier, ETourVramTier::Constrained8GB);
		TestTrue(TEXT("CLI override sets bOverrideActive"), CliMb8.bOverrideActive && CliMb8.EffectiveVramMB == 8192);

		const FTourVramProbeResult CliTier8 = ResolveVramProfile(TEXT("-TourVramTier=8gb"), 16303, 15227, TEXT("RTX 5070 Ti"));
		TestEqual(TEXT("CLI -TourVramTier=8gb overrides to Constrained8GB"), CliTier8.ResolvedTier, ETourVramTier::Constrained8GB);

		const FTourVramProbeResult CliWinsCvar = ResolveVramProfile(TEXT("-TourVramTier=12gb"), 16303, 15227, TEXT("RTX 5070 Ti"), 8192, TEXT("8gb"));
		TestEqual(TEXT("CLI -TourVramTier takes priority over CVar override"), CliWinsCvar.ResolvedTier, ETourVramTier::Standard12GB);

		const FTourVramProbeResult CvarMb8 = ResolveVramProfile(TEXT(""), 16303, 15227, TEXT("RTX 5070 Ti"), 8192, TEXT("auto"));
		TestEqual(TEXT("CVar VramOverrideMB=8192 simulates Constrained8GB"), CvarMb8.ResolvedTier, ETourVramTier::Constrained8GB);

		const FTourVramProbeResult InvalidCli = ResolveVramProfile(TEXT("-TourVramTier=bogus"), 8192, 7400, TEXT("RTX 4060"));
		TestEqual(TEXT("Invalid CLI tier falls back cleanly to detected hardware 8 GB"), InvalidCli.ResolvedTier, ETourVramTier::Constrained8GB);
		TestFalse(TEXT("Invalid CLI tier leaves bOverrideActive == false"), InvalidCli.bOverrideActive);

		// Strict upper-bound semantics: Low/Medium presets are NEVER upgraded by VRAM tiering
		TestEqual(TEXT("Low preset VSM 512 stays 512 on Constrained8GB"),
			ResolveEffectiveVsmPhysicalPages(512, ETourVramTier::Constrained8GB, false), 512);
		TestEqual(TEXT("Medium preset VSM 1024 stays 1024 on Constrained8GB"),
			ResolveEffectiveVsmPhysicalPages(1024, ETourVramTier::Constrained8GB, false), 1024);
		TestEqual(TEXT("Epic preset VSM 4096 caps to 2048 on Constrained8GB"),
			ResolveEffectiveVsmPhysicalPages(4096, ETourVramTier::Constrained8GB, false), 2048);
		TestEqual(TEXT("Epic preset VSM 4096 stays 4096 on High16GBPlus on-track"),
			ResolveEffectiveVsmPhysicalPages(4096, ETourVramTier::High16GBPlus, false), 4096);
		TestEqual(TEXT("Showroom caps Epic VSM 4096 to 2048 even on High16GBPlus"),
			ResolveEffectiveVsmPhysicalPages(4096, ETourVramTier::High16GBPlus, true), ShowroomVsmMaxPhysicalPages);

		TestEqual(TEXT("Epic TSR 150% stays 150% on High16GBPlus on-track TSR"),
			ResolveEffectiveTsrHistoryScreenPercentage(150, ETourVramTier::High16GBPlus, false, false), 150);
		TestEqual(TEXT("Epic TSR 150% caps to 100% on Constrained8GB"),
			ResolveEffectiveTsrHistoryScreenPercentage(150, ETourVramTier::Constrained8GB, false, false), 100);
		TestEqual(TEXT("Showroom caps Epic TSR 150% to 100% on High16GBPlus"),
			ResolveEffectiveTsrHistoryScreenPercentage(150, ETourVramTier::High16GBPlus, true, false), ShowroomTsrHistoryScreenPercentage);
		TestEqual(TEXT("Active DLSS caps TSR History 150% to 100% on High16GBPlus"),
			ResolveEffectiveTsrHistoryScreenPercentage(150, ETourVramTier::High16GBPlus, false, true), 100);

		TestEqual(TEXT("Medium Lumen Atlas 2048 stays 2048 on Constrained8GB (never upgraded)"),
			ResolveEffectiveLumenSurfaceCacheAtlasSize(2048, ETourVramTier::Constrained8GB), 2048);
		TestEqual(TEXT("Epic Lumen Atlas 4096 caps to 2048 on Constrained8GB"),
			ResolveEffectiveLumenSurfaceCacheAtlasSize(4096, ETourVramTier::Constrained8GB), 2048);
		TestEqual(TEXT("Epic Lumen Atlas 4096 stays 4096 on High16GBPlus"),
			ResolveEffectiveLumenSurfaceCacheAtlasSize(4096, ETourVramTier::High16GBPlus), 4096);

		TestEqual(TEXT("Epic Streaming Pool 2048 caps to 1024 on Constrained8GB"),
			ResolveEffectiveStreamingPoolSizeMB(2048, ETourVramTier::Constrained8GB), 1024);
		TestEqual(TEXT("Epic Streaming Pool 2048 stays 2048 on High16GBPlus"),
			ResolveEffectiveStreamingPoolSizeMB(2048, ETourVramTier::High16GBPlus), 2048);
	}

	// =========================================================================
	// 2. Live CVar Application: <= 8 GB Tier & Showroom RT Pool Reclamation + Restore
	// =========================================================================
	{
		FScopedCvarInt SgShadow(TEXT("sg.ShadowQuality"), 3);
		FScopedCvarInt SgAA(TEXT("sg.AntiAliasingQuality"), 3);
		FScopedCvarInt SgGI(TEXT("sg.GlobalIlluminationQuality"), 3);
		FScopedCvarInt SgTex(TEXT("sg.TextureQuality"), 3);
		FScopedCvarInt SgRefl(TEXT("sg.ReflectionQuality"), 3);
		FScopedCvarInt VsmPages(TEXT("r.Shadow.Virtual.MaxPhysicalPages"), 4096);
		FScopedCvarInt TsrHist(TEXT("r.TSR.History.ScreenPercentage"), 150);
		FScopedCvarInt AtlasSize(TEXT("r.LumenScene.SurfaceCache.AtlasSize"), 4096);
		FScopedCvarInt StreamPool(TEXT("r.Streaming.PoolSize"), 2048);
		FScopedCvarInt StreamTemp(TEXT("r.Streaming.MaxTempMemoryAllowed"), 16);
		FScopedCvarInt RtPoolMin(TEXT("r.RenderTargetPoolMin"), 1000);
		FScopedCvarInt FrontLayer(TEXT("r.Lumen.TranslucencyReflections.FrontLayer.Allow"), 0);
		FScopedCvarFloat MaxRough(TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp"), 0.36f);
		FScopedCvarInt SpgDown(TEXT("r.Lumen.ScreenProbeGather.DownsampleFactor"), 32);

		if (SgShadow.Var && SgAA.Var && SgGI.Var && SgTex.Var && SgRefl.Var &&
			VsmPages.Var && TsrHist.Var && AtlasSize.Var && StreamPool.Var && RtPoolMin.Var &&
			FrontLayer.Var && MaxRough.Var && SpgDown.Var)
		{
			SgShadow.Var->Set(3, ECVF_SetByScalability);
			SgAA.Var->Set(3, ECVF_SetByScalability);
			SgGI.Var->Set(3, ECVF_SetByScalability);
			SgTex.Var->Set(3, ECVF_SetByScalability);
			SgRefl.Var->Set(3, ECVF_SetByScalability);
			VsmPages.Var->Set(4096, ECVF_SetByScalability);
			TsrHist.Var->Set(150, ECVF_SetByScalability);
			AtlasSize.Var->Set(4096, ECVF_SetByScalability);
			StreamPool.Var->Set(2048, ECVF_SetByScalability);
			FrontLayer.Var->Set(0, ECVF_SetByScalability);
			MaxRough.Var->Set(0.36f, ECVF_SetByScalability);
			SpgDown.Var->Set(32, ECVF_SetByScalability);

			// 2a. 16 GB+ Showroom entry: preserves FrontLayer=1, MaxRough>=0.45, Epic SPG=32,
			//     while reclaiming VSM 4096->2048 and TSR History 150->100.
			SetTestOverride(true, ETourVramTier::High16GBPlus, 16384);
			RefreshAndApplyActiveBudget(/*bInShowroom=*/false, /*bDlssActive=*/false, false);
			TestEqual(TEXT("16GB+ on-track Epic VSM stays 4096"), VsmPages.Var->GetInt(), 4096);
			TestEqual(TEXT("16GB+ on-track Epic TSR History stays 150"), TsrHist.Var->GetInt(), 150);

			FTourLookDev::SetShowroomHeroRendering(true);
			TestTrue(TEXT("IsShowroomHeroRenderingActive() == true"), FTourLookDev::IsShowroomHeroRenderingActive());
			TestEqual(TEXT("Showroom preserves FrontLayer.Allow == 1"), FrontLayer.Var->GetInt(), 1);
			TestTrue(TEXT("Showroom preserves MaxRoughness >= ShowroomMaxRoughnessToTraceReflections"),
				MaxRough.Var->GetFloat() >= FTourLookDev::ShowroomMaxRoughnessToTraceReflections - 1.e-3f);
			TestEqual(TEXT("Showroom preserves Epic SPG == 32"), SpgDown.Var->GetInt(), 32);
			TestEqual(TEXT("Showroom reclaims VSM MaxPhysicalPages == 2048"), VsmPages.Var->GetInt(), 2048);
			TestEqual(TEXT("Showroom reclaims TSR History == 100"), TsrHist.Var->GetInt(), 100);

			// Leaving Showroom restores 16 GB+ on-track Epic 4096 / 150 cleanly.
			FTourLookDev::SetShowroomHeroRendering(false);
			TestFalse(TEXT("IsShowroomHeroRenderingActive() == false"), FTourLookDev::IsShowroomHeroRenderingActive());
			TestEqual(TEXT("Leaving Showroom restores Epic FrontLayer == 0"), FrontLayer.Var->GetInt(), 0);
			TestEqual(TEXT("Leaving Showroom restores 16GB+ Epic VSM == 4096"), VsmPages.Var->GetInt(), 4096);
			TestEqual(TEXT("Leaving Showroom restores 16GB+ Epic TSR History == 150"), TsrHist.Var->GetInt(), 150);

			// 2b. <= 8 GB tier: caps all 5 budgets cleanly on Epic and stays capped after leaving Showroom.
			SetTestOverride(true, ETourVramTier::Constrained8GB, 8192);
			RefreshAndApplyActiveBudget(/*bInShowroom=*/false, /*bDlssActive=*/false, false);
			TestEqual(TEXT("<=8GB applies VSM MaxPhysicalPages == 2048"), VsmPages.Var->GetInt(), 2048);
			TestEqual(TEXT("<=8GB applies TSR History == 100"), TsrHist.Var->GetInt(), 100);
			TestEqual(TEXT("<=8GB applies Lumen SurfaceCache == 2048"), AtlasSize.Var->GetInt(), 2048);
			TestEqual(TEXT("<=8GB applies Streaming Pool == 1024"), StreamPool.Var->GetInt(), 1024);
			TestEqual(TEXT("<=8GB applies RenderTargetPoolMin == 512"), RtPoolMin.Var->GetInt(), 512);
			if (StreamTemp.Var)
			{
				TestEqual(TEXT("<=8GB applies MaxTempMemoryAllowed == 12"), StreamTemp.Var->GetInt(), 12);
			}

			FTourLookDev::SetShowroomHeroRendering(true);
			FTourLookDev::SetShowroomHeroRendering(false);
			TestEqual(TEXT("<=8GB stays capped at VSM 2048 after leaving Showroom"), VsmPages.Var->GetInt(), 2048);
			TestEqual(TEXT("<=8GB stays capped at TSR History 100 after leaving Showroom"), TsrHist.Var->GetInt(), 100);

			SetTestOverride(false);
		}
	}

	// =========================================================================
	// 3. Native TSR Dynamic Resolution & DLSS 4.5 / Streamline Config Contracts
	// =========================================================================
	{
		using namespace TourSettings;

		// CLI parsing: -TourUpscaler=TSRDynamic alias & explicit dynamic-res flags + clamping
		const FUpscaling DynAlias = ResolveUpscaling(TEXT("-TourUpscaler=TSRDynamic -TourDynamicResTargetFps=120 -TourDynamicResMinPct=72 -TourDynamicResMaxPct=98"));
		TestEqual(TEXT("TSRDynamic alias maps to EUpscaler::Native"), DynAlias.Mode, EUpscaler::Native);
		TestTrue(TEXT("TSRDynamic alias enables bDynamicResolution"), DynAlias.bDynamicResolution);
		TestEqual(TEXT("DynamicResTargetFps parsed == 120"), DynAlias.DynamicResTargetFps, 120);
		TestTrue(TEXT("DynamicResMinPct parsed == 72"), FMath::IsNearlyEqual(DynAlias.DynamicResMinScreenPercentage, 72.f, 0.01f));
		TestTrue(TEXT("DynamicResMaxPct parsed == 98"), FMath::IsNearlyEqual(DynAlias.DynamicResMaxScreenPercentage, 98.f, 0.01f));

		const FUpscaling Clamped = ResolveUpscaling(TEXT("-TourDynamicRes=1 -TourDynamicResTargetFps=999 -TourDynamicResMinPct=10 -TourDynamicResMaxPct=500"));
		TestTrue(TEXT("Out-of-range DynamicRes fields clamp safely"),
			Clamped.bDynamicResolution &&
			Clamped.DynamicResTargetFps == 240 &&
			FMath::IsNearlyEqual(Clamped.DynamicResMinScreenPercentage, 50.f, 0.01f) &&
			FMath::IsNearlyEqual(Clamped.DynamicResMaxScreenPercentage, 100.f, 0.01f));

		// ResolveDynamicResConfig contract: active for Native TSR, mutually exclusive with active DLSS and fixed-step
		const TourLookDev::FTourDynamicResConfig EnabledCfg =
			FTourLookDev::ResolveDynamicResConfig(DynAlias, /*bDlssActive=*/false, /*bAllowDynamicRes=*/true);
		TestTrue(TEXT("Native TSR DynamicRes enables OperationMode == 2"), EnabledCfg.bEnabled && EnabledCfg.OperationMode == 2);
		TestTrue(TEXT("120 FPS budget == 8.333 ms"), FMath::IsNearlyEqual(EnabledCfg.FrameTimeBudgetMs, 1000.0f / 120.0f, 0.02f));
		TestEqual(TEXT("Anti-oscillation MinResolutionChangePeriod == 8"), EnabledCfg.MinResolutionChangePeriod, 8);

		const TourLookDev::FTourDynamicResConfig DlssConflictCfg =
			FTourLookDev::ResolveDynamicResConfig(DynAlias, /*bDlssActive=*/true, /*bAllowDynamicRes=*/true);
		TestFalse(TEXT("Active DLSS disables UE DynamicRes (OperationMode == 0)"),
			DlssConflictCfg.bEnabled || DlssConflictCfg.OperationMode != 0);

		const TourLookDev::FTourDynamicResConfig FixedStepCfg =
			FTourLookDev::ResolveDynamicResConfig(DynAlias, /*bDlssActive=*/false, /*bAllowDynamicRes=*/false);
		TestFalse(TEXT("Fixed-timestep/stability mode disables DynamicRes (OperationMode == 0)"),
			FixedStepCfg.bEnabled || FixedStepCfg.OperationMode != 0);

		// Live CVar application for ApplyDynamicResCVars
		{
			FScopedCvarInt OpMode(TEXT("r.DynamicRes.OperationMode"), 0);
			FScopedCvarFloat MinSp(TEXT("r.DynamicRes.MinScreenPercentage"), 70.0f);
			FScopedCvarFloat MaxSp(TEXT("r.DynamicRes.MaxScreenPercentage"), 100.0f);
			FScopedCvarFloat BudgetMs(TEXT("r.DynamicRes.FrameTimeBudget"), 33.3f);
			FScopedCvarInt ChangePeriod(TEXT("r.DynamicRes.MinResolutionChangePeriod"), 8);

			FTourLookDev::ApplyDynamicResCVars(EnabledCfg);
			if (OpMode.Var && MinSp.Var && MaxSp.Var && BudgetMs.Var && ChangePeriod.Var)
			{
				TestEqual(TEXT("ApplyDynamicResCVars sets r.DynamicRes.OperationMode == 2"), OpMode.Var->GetInt(), 2);
				TestTrue(TEXT("ApplyDynamicResCVars sets r.DynamicRes.MinScreenPercentage == 72"),
					FMath::IsNearlyEqual(MinSp.Var->GetFloat(), 72.0f, 0.05f));
				TestTrue(TEXT("ApplyDynamicResCVars sets r.DynamicRes.MaxScreenPercentage == 98"),
					FMath::IsNearlyEqual(MaxSp.Var->GetFloat(), 98.0f, 0.05f));
				TestTrue(TEXT("ApplyDynamicResCVars sets r.DynamicRes.FrameTimeBudget == 8.333"),
					FMath::IsNearlyEqual(BudgetMs.Var->GetFloat(), 1000.0f / 120.0f, 0.05f));
				TestEqual(TEXT("ApplyDynamicResCVars sets MinResolutionChangePeriod == 8"), ChangePeriod.Var->GetInt(), 8);

				FTourLookDev::ApplyDynamicResCVars(DlssConflictCfg);
				TestEqual(TEXT("Disabling DynamicRes restores r.DynamicRes.OperationMode == 0"), OpMode.Var->GetInt(), 0);
			}
		}

		// UserSettings.ini persistence round-trip for DynamicRes fields (without changing Options().Num() == 45)
		{
			FTourSettings S;
			ResetToDefaults(S);
			TestFalse(TEXT("Default bDynamicResolution == false (zero regression)"), S.bDynamicResolution);
			S.bDynamicResolution = true;
			S.DynamicResTargetFps = 120;
			S.DynamicResMinScreenPercentage = 80.0f;
			S.DynamicResMaxScreenPercentage = 100.0f;

			const FString Dir = FPaths::ProjectSavedDir() / TEXT("Settings/Tests");
			IFileManager::Get().MakeDirectory(*Dir, true);
			const FString Path = Dir / TEXT("Perf20DynResSettingsTest.ini");
			IFileManager::Get().Delete(*Path, false, true, true);

			FString Err;
			TestTrue(TEXT("Save DynamicRes settings to INI"), SaveToFile(S, Path, &Err));
			FTourSettings Loaded;
			ResetToDefaults(Loaded);
			TestTrue(TEXT("Load DynamicRes settings from INI"), LoadFromFile(Loaded, Path, &Err));
			TestTrue(TEXT("DynamicRes settings round-trip cleanly"),
				Loaded.bDynamicResolution &&
				Loaded.DynamicResTargetFps == 120 &&
				FMath::IsNearlyEqual(Loaded.DynamicResMinScreenPercentage, 80.0f, 0.05f) &&
				FMath::IsNearlyEqual(Loaded.DynamicResMaxScreenPercentage, 100.0f, 0.05f));
			IFileManager::Get().Delete(*Path, false, true, true);
		}

		// ParseCommandLine & Resolve integration for -TourUpscaler=TSRDynamic & -TourDynamicResTargetFps
		{
			FTourSettings Defaults;
			ResetToDefaults(Defaults);
			const FCliOverrides Cli = ParseCommandLine(TEXT("-TourUpscaler=TSRDynamic -TourDynamicResTargetFps=90 -TourDynamicResMinPct=75"));
			const FTourSettings Res = Resolve(Defaults, Defaults, Cli);
			TestTrue(TEXT("ParseCommandLine/Resolve enables Native TSR DynamicRes"),
				Res.Upscaler == EUpscaler::Native &&
				Res.bDynamicResolution &&
				Res.DynamicResTargetFps == 90 &&
				FMath::IsNearlyEqual(Res.DynamicResMinScreenPercentage, 75.0f, 0.01f));
		}

		// PerfOverlay upscaling tag formatting for TSR DynamicRes
		{
			TCHAR Buf[48];
			TourLookDev::FTourUpscalingState St;
			St.ResolvedMode = EUpscaler::Native;
			St.bActiveDlss = false;
			St.bDynamicResolution = true;
			St.DynamicResTargetFps = 90.0f;
			TourPerf::FormatUpscalingTag(St, Buf, UE_ARRAY_COUNT(Buf));
			TestEqual(TEXT("PerfOverlay formats TSR DynamicRes 90Hz tag"), FString(Buf), FString(TEXT("TSR Dyn 90Hz")));
		}
	}

	// =========================================================================
	// 4. Performance 2.2 Wave 2.2A Guardrails (Item 582):
	//    - A1: Zero dead dummy r.D3D12.PSO.DiskCache CVars in DefaultEngine.ini
	//          (UE 5.9 deprecated D3D12.PSO.DiskCache in favor of FPipelineFileCacheManager)
	//    - A2: Niagara shelter sentinel fits losslessly in FVector3f (<= 2^24)
	//    - A3: ShowroomMaxRoughnessToTraceReflections == 0.28f (hero paint/glass preserved)
	// =========================================================================
	{
		FConfigFile EngineIni;
		EngineIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultEngine.ini"));
		int32 DeadDiskCache = 0;
		TestFalse(TEXT("Wave 2.2A (A1): No dead dummy r.D3D12.PSO.DiskCache CVar in DefaultEngine.ini"),
			EngineIni.GetInt(TEXT("SystemSettings"), TEXT("r.D3D12.PSO.DiskCache"), DeadDiskCache));

		const TourWeather::FRainNiagaraFrameParams DefaultRainParams;
		constexpr double FloatExactMax = 16777216.0;
		TestTrue(TEXT("Wave 2.2A (A2): Default ShelterMinCm fits losslessly in FVector3f"),
			DefaultRainParams.ShelterMinCm.GetAbsMax() < FloatExactMax);
		TestTrue(TEXT("Wave 2.2A (A2): Default ShelterMaxCm fits losslessly in FVector3f"),
			DefaultRainParams.ShelterMaxCm.GetAbsMax() < FloatExactMax);

		TestTrue(TEXT("Wave 2.2A (A3): ShowroomMaxRoughnessToTraceReflections == 0.28f"),
			FMath::IsNearlyEqual(FTourLookDev::ShowroomMaxRoughnessToTraceReflections, 0.28f, 1.e-4f));
	}

	// =========================================================================
	// 5. Performance 2.2 Wave 2.2B + 2.2C Guardrails (Item 587):
	//    - B1: UTourVfxQuadMeshComponent bounds hysteresis suppresses per-frame MarkRenderTransformDirty
	//    - B2: Dedicated watertight 10-15k-tri GT3 shadow proxies (1 slot, 0 HWRT) & wheel shadow hysteresis
	//    - C3: <= 8 GB VRAM Nanite streaming pool (256 MB) & GroundMask resolution (1024) caps
	//    - C1: Non-conflicting FTourHudPanelCadenceGate dirty-on-change & cadence throttle
	// =========================================================================
	{
		// B1: Bounds hysteresis on UTourVfxQuadMeshComponent
		UTourVfxQuadMeshComponent* VfxComp = NewObject<UTourVfxQuadMeshComponent>(GetTransientPackage());
		if (TestNotNull(TEXT("Wave 2.2B (B1): UTourVfxQuadMeshComponent constructed"), VfxComp))
		{
			TArray<FVector> Verts = {
				FVector(-10.0, -10.0, 0.0), FVector(10.0, -10.0, 0.0),
				FVector(10.0,  10.0, 0.0), FVector(-10.0,  10.0, 0.0),
			};
			TArray<int32> Tris = { 0, 1, 2, 0, 2, 3 };
			TArray<FVector> Normals = { FVector::UpVector, FVector::UpVector, FVector::UpVector, FVector::UpVector };
			TArray<FVector2D> UV0 = { FVector2D(0, 0), FVector2D(1, 0), FVector2D(1, 1), FVector2D(0, 1) };
			TArray<FVector2D> UV1 = { FVector2D(0, 0), FVector2D(0, 0), FVector2D(0, 0), FVector2D(0, 0) };
			TArray<FLinearColor> Cols = { FLinearColor::White, FLinearColor::White, FLinearColor::White, FLinearColor::White };
			VfxComp->CreateMeshSection_LinearColor(0, Verts, Tris, Normals, UV0, UV1, Cols, true, 1);
			VfxComp->ResetUpdateStats();
			// First dynamic move outside exact create bounds triggers one padded bounds update;
			// subsequent moves within the 25 m XY hysteresis pad trigger 0 additional transform dirties.
			for (int32 Step = 1; Step <= 6; ++Step)
			{
				const double Shift = double(Step) * 100.0; // +1 m per step (well inside 25 m pad)
				for (FVector& V : Verts) { V.X += 100.0; }
				VfxComp->UpdateMeshSection_LinearColor(0, Verts, Normals, UV0, UV1, Cols, true, 1);
				(void)Shift;
			}
			TestEqual(TEXT("Wave 2.2B (B1): 6 consecutive 1 m moves dirty RenderTransform only once (bounds hysteresis)"),
				VfxComp->GetLastUpdateStats().TransformDirtyCount, uint64(1));
		}

		// B2: Dedicated watertight GT3 shadow proxy meshes + wheel shadow distance hysteresis
		const TCHAR* ShadowProxyPaths[] = {
			TEXT("/Game/Vehicle/GT3/SM_GT3_ShadowProxy.SM_GT3_ShadowProxy"),
			TEXT("/Game/Vehicle/Porsche992GT3R/SM_Porsche992GT3R_ShadowProxy.SM_Porsche992GT3R_ShadowProxy"),
			TEXT("/Game/Vehicle/MercedesAmgGT3Evo/SM_MercedesAmgGT3Evo_ShadowProxy.SM_MercedesAmgGT3Evo_ShadowProxy"),
			TEXT("/Game/Vehicle/BmwM4GT3/SM_BmwM4GT3_ShadowProxy.SM_BmwM4GT3_ShadowProxy"),
			TEXT("/Game/Vehicle/McLaren720SGT3/SM_McLaren720SGT3_ShadowProxy.SM_McLaren720SGT3_ShadowProxy"),
		};
		for (const TCHAR* ProxyPath : ShadowProxyPaths)
		{
			UStaticMesh* ProxyMesh = LoadObject<UStaticMesh>(nullptr, ProxyPath);
			if (TestNotNull(FString::Printf(TEXT("Wave 2.2B (B2): Load %s"), ProxyPath), ProxyMesh))
			{
				TestFalse(FString::Printf(TEXT("Wave 2.2B (B2): %s disables HWRT BLAS"), *ProxyMesh->GetName()),
					ProxyMesh->bSupportRayTracing);
				TestEqual(FString::Printf(TEXT("Wave 2.2B (B2): %s has 1 material slot"), *ProxyMesh->GetName()),
					ProxyMesh->GetStaticMaterials().Num(), 1);
				if (ProxyMesh->GetRenderData() && ProxyMesh->GetRenderData()->LODResources.Num() > 0)
				{
					const int32 Tris = ProxyMesh->GetRenderData()->LODResources[0].GetNumTriangles();
					TestTrue(FString::Printf(TEXT("Wave 2.2B (B2): %s tris (%d) in [10k, 15k]"), *ProxyMesh->GetName(), Tris),
						Tris >= ATourCarBody::DedicatedShadowProxyMinTris && Tris <= ATourCarBody::DedicatedShadowProxyMaxTris);
				}
			}
		}
		TestTrue(TEXT("Wave 2.2B (B2): Wheel shadow stays ON for focus/showroom at 50 m"),
			ATourCarBody::ComputeWheelShadowEnabled(5000.0, false, true));
		TestTrue(TEXT("Wave 2.2B (B2): Wheel shadow ON at 20 m"),
			ATourCarBody::ComputeWheelShadowEnabled(2000.0, true, false));
		TestTrue(TEXT("Wave 2.2B (B2): Wheel shadow hysteresis stays ON at 28 m when moving away"),
			ATourCarBody::ComputeWheelShadowEnabled(2800.0, true, false));
		TestFalse(TEXT("Wave 2.2B (B2): Wheel shadow disables beyond 30 m (35 m)"),
			ATourCarBody::ComputeWheelShadowEnabled(3500.0, true, false));
		TestFalse(TEXT("Wave 2.2B (B2): Wheel shadow hysteresis stays OFF at 28 m when approaching"),
			ATourCarBody::ComputeWheelShadowEnabled(2800.0, false, false));
		TestTrue(TEXT("Wave 2.2B (B2): Wheel shadow restores below 26 m (24 m)"),
			ATourCarBody::ComputeWheelShadowEnabled(2400.0, false, false));

		// C3: 8 GB VRAM Nanite streaming pool & GroundMask resolution caps
		TestEqual(TEXT("Wave 2.2C (C3): <=8GB caps Nanite streaming pool to 256 MB"),
			ResolveEffectiveNaniteStreamingPoolSizeMB(512, ETourVramTier::Constrained8GB), 256);
		TestEqual(TEXT("Wave 2.2C (C3): 12GB caps Nanite streaming pool to 384 MB"),
			ResolveEffectiveNaniteStreamingPoolSizeMB(512, ETourVramTier::Standard12GB), 384);
		TestEqual(TEXT("Wave 2.2C (C3): 16GB+ preserves Nanite streaming pool 512 MB"),
			ResolveEffectiveNaniteStreamingPoolSizeMB(512, ETourVramTier::High16GBPlus), 512);
		TestEqual(TEXT("Wave 2.2C (C3): <=8GB GroundMask max resolution == 1024"),
			ResolveGroundMaskMaxResolution(ETourVramTier::Constrained8GB), 1024);
		TestEqual(TEXT("Wave 2.2C (C3): 16GB+ GroundMask max resolution == 2048"),
			ResolveGroundMaskMaxResolution(ETourVramTier::High16GBPlus), 2048);

		// C1: Non-conflicting tiered HUD invalidation cadence gate
		TourSlateInvalidation::FTourHudPanelCadenceGate Gate;
		Gate.Tier = TourSlateInvalidation::ETourHudCadenceTier::Medium5Hz;
		TestTrue(TEXT("Wave 2.2C (C1): Cadence gate refreshes on first tick"), Gate.ShouldRefresh(0.0, 100u));
		TestFalse(TEXT("Wave 2.2C (C1): Cadence gate throttles unchanged data at +50 ms"), Gate.ShouldRefresh(0.05, 100u));
		TestTrue(TEXT("Wave 2.2C (C1): Cadence gate refreshes immediately on data hash change"), Gate.ShouldRefresh(0.06, 101u));
		TestTrue(TEXT("Wave 2.2C (C1): Cadence gate refreshes after 200 ms interval"), Gate.ShouldRefresh(0.27, 101u));
	}

	// =========================================================================
	// 6. Performance 2.3 Wave 2.3A Guardrails (Item 600):
	//    - A1: Showroom preserves HitLighting.ForceOpaque=0 while on-track Epic uses 1;
	//          Constrained8GB caps MaxRoughnessToTraceClamp <= 0.30 (12/16 GB keep 0.36/0.45)
	//    - A2: Epic PostProcess MotionBlurQuality=3 + HalfResGather=1 + DoFQuality=2 + DOF.TAA=0
	//          (Ultra @Cine preserves 4/0/4/1); shared SM_WheelRadialBlurDisc static mesh (72 tris,
	//          0 HWRT) + HeroClose-only (35 m DistantMid) visibility cull
	//    - A3: Constrained8GB caps RT Pool target <= 1450 MB, DoFQuality=0, LightShaftQuality=0,
	//          and disables r.AnisotropicMaterials via ResolveAnisotropicMaterialsGate
	// =========================================================================
	{
		using namespace TourVramBudget;

		// A1 & A3 (Perf 2.3A + Perf 2.4 Item 621): VRAM tier reflection, DoF, LightShaft, VRT Mode, and Anisotropy caps
		TestTrue(TEXT("Wave 2.3A/2.4 (A1): <=8GB caps Lumen reflection roughness to 0.30 on track"),
			FMath::IsNearlyEqual(ResolveEffectiveLumenReflectionMaxRoughness(0.36f, ETourVramTier::Constrained8GB, false),
				Constrained8GBMaxReflectionRoughness, 1.e-4f));
		TestTrue(TEXT("Wave 2.3A (A1): 16GB+ preserves Epic Lumen reflection roughness 0.36 on track"),
			FMath::IsNearlyEqual(ResolveEffectiveLumenReflectionMaxRoughness(0.36f, ETourVramTier::High16GBPlus, false), 0.36f, 1.e-4f));
		TestTrue(TEXT("Wave 2.3A (A1): Showroom preserves >= 0.28 reflection roughness floor even on 8 GB"),
			ResolveEffectiveLumenReflectionMaxRoughness(0.20f, ETourVramTier::Constrained8GB, true) >= 0.28f - 1.e-4f);
		TestEqual(TEXT("Wave 2.3A (A3): <=8GB caps DepthOfFieldQuality to 0"),
			ResolveEffectiveDepthOfFieldQuality(2, ETourVramTier::Constrained8GB), 0);
		TestEqual(TEXT("Wave 2.3A (A3): 16GB+ preserves Epic DepthOfFieldQuality 2"),
			ResolveEffectiveDepthOfFieldQuality(2, ETourVramTier::High16GBPlus), 2);
		TestEqual(TEXT("Wave 2.3A (A3): <=8GB caps LightShaftQuality to 0"),
			ResolveEffectiveLightShaftQuality(1, ETourVramTier::Constrained8GB), 0);
		TestEqual(TEXT("Wave 2.3A (A3): 16GB+ preserves LightShaftQuality 1"),
			ResolveEffectiveLightShaftQuality(1, ETourVramTier::High16GBPlus), 1);
		TestFalse(TEXT("Wave 2.3A (A3): <=8GB disables AnisotropicMaterials"),
			DoesTierAllowAnisotropicMaterials(ETourVramTier::Constrained8GB));
		TestTrue(TEXT("Wave 2.3A (A3): 12GB/16GB+ keep AnisotropicMaterials enabled"),
			DoesTierAllowAnisotropicMaterials(ETourVramTier::Standard12GB) &&
			DoesTierAllowAnisotropicMaterials(ETourVramTier::High16GBPlus));
		TestFalse(TEXT("Wave 2.3A (A3): ResolveAnisotropicMaterialsGate blocks rain anisotropy when VRAM tier disallows"),
			TourWeather::ResolveAnisotropicMaterialsGate(0.95f, false, true, false));
		TestTrue(TEXT("Wave 2.3A (A3): ResolveAnisotropicMaterialsGate keeps rain anisotropy on 12/16 GB"),
			TourWeather::ResolveAnisotropicMaterialsGate(0.95f, false, false, true));
		TestTrue(TEXT("Wave 2.3A (A3): <=8GB TargetRenderTargetPoolPeakMB <= 1450"),
			GetBudgetForTier(ETourVramTier::Constrained8GB).TargetRenderTargetPoolPeakMB <= 1450);

		// A2: Epic vs Ultra PostProcessQuality scalability checks
		FConfigFile ScalabilityIni;
		ScalabilityIni.Read(FPaths::ProjectConfigDir() / TEXT("DefaultScalability.ini"));
		int32 EpicMbQ = -1, EpicMbHalf = -1, EpicDofQ = -1, EpicDofTaa = -1, EpicDofRing = -1, EpicDofAcc = -1;
		int32 CineMbQ = -1, CineMbHalf = -1, CineDofQ = -1, CineDofTaa = -1, CineDofRing = -1;
		TestTrue(TEXT("Wave 2.3A (A2): Epic PostProcess MotionBlurQuality == 3"),
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@3"), TEXT("r.MotionBlurQuality"), EpicMbQ) && EpicMbQ == 3);
		TestTrue(TEXT("Wave 2.3A (A2): Epic PostProcess MotionBlur.HalfResGather == 1"),
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@3"), TEXT("r.MotionBlur.HalfResGather"), EpicMbHalf) && EpicMbHalf == 1);
		TestTrue(TEXT("Wave 2.3A (A2): Epic PostProcess DepthOfFieldQuality == 2"),
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@3"), TEXT("r.DepthOfFieldQuality"), EpicDofQ) && EpicDofQ == 2);
		TestTrue(TEXT("Wave 2.3A (A2): Epic PostProcess DOF.TemporalAAQuality == 0, RingCount == 3, AccumulatorQuality == 0"),
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@3"), TEXT("r.DOF.TemporalAAQuality"), EpicDofTaa) && EpicDofTaa == 0 &&
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@3"), TEXT("r.DOF.Gather.RingCount"), EpicDofRing) && EpicDofRing == 3 &&
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@3"), TEXT("r.DOF.Gather.AccumulatorQuality"), EpicDofAcc) && EpicDofAcc == 0);
		TestTrue(TEXT("Wave 2.3A (A2): Ultra (@Cine) preserves MotionBlurQuality == 4 & HalfResGather == 0"),
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@Cine"), TEXT("r.MotionBlurQuality"), CineMbQ) && CineMbQ == 4 &&
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@Cine"), TEXT("r.MotionBlur.HalfResGather"), CineMbHalf) && CineMbHalf == 0);
		TestTrue(TEXT("Wave 2.3A (A2): Ultra (@Cine) preserves DepthOfFieldQuality == 4, DOF.TemporalAAQuality == 1, RingCount == 5"),
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@Cine"), TEXT("r.DepthOfFieldQuality"), CineDofQ) && CineDofQ == 4 &&
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@Cine"), TEXT("r.DOF.TemporalAAQuality"), CineDofTaa) && CineDofTaa == 1 &&
			ScalabilityIni.GetInt(TEXT("PostProcessQuality@Cine"), TEXT("r.DOF.Gather.RingCount"), CineDofRing) && CineDofRing == 5);

		// A2: Shared SM_WheelRadialBlurDisc static mesh asset & HeroClose-only visibility policy
		UStaticMesh* BlurMesh = LoadObject<UStaticMesh>(nullptr, ATourCarBody::WheelRadialBlurDiscMeshPath);
		if (TestNotNull(TEXT("Wave 2.3A (A2): Load shared /Game/Vehicle/SM_WheelRadialBlurDisc"), BlurMesh))
		{
			TestFalse(TEXT("Wave 2.3A (A2): SM_WheelRadialBlurDisc disables HWRT BLAS"), BlurMesh->bSupportRayTracing);
			TestEqual(TEXT("Wave 2.3A (A2): SM_WheelRadialBlurDisc has 1 material slot"), BlurMesh->GetStaticMaterials().Num(), 1);
			if (BlurMesh->GetRenderData() && BlurMesh->GetRenderData()->LODResources.Num() > 0)
			{
				TestEqual(TEXT("Wave 2.3A (A2): SM_WheelRadialBlurDisc has 72 tris"),
					BlurMesh->GetRenderData()->LODResources[0].GetNumTriangles(), 72);
			}
		}
		TestTrue(TEXT("Wave 2.3A (A2): WheelBlurDisc visible in HeroClose when spinning"),
			ATourCarBody::ComputeWheelBlurDiscVisible(0.5f, ATourCarBody::ERivalDetailTier::HeroClose, false));
		TestFalse(TEXT("Wave 2.3A (A2): WheelBlurDisc culled in DistantMid (>35 m)"),
			ATourCarBody::ComputeWheelBlurDiscVisible(0.9f, ATourCarBody::ERivalDetailTier::DistantMid, false));
		TestFalse(TEXT("Wave 2.3A (A2): WheelBlurDisc culled in DistantFar (>65 m)"),
			ATourCarBody::ComputeWheelBlurDiscVisible(0.9f, ATourCarBody::ERivalDetailTier::DistantFar, false));
		TestFalse(TEXT("Wave 2.3A (A2): WheelBlurDisc disabled in Showroom"),
			ATourCarBody::ComputeWheelBlurDiscVisible(0.9f, ATourCarBody::ERivalDetailTier::HeroClose, true));

		// A1: Showroom toggles HitLighting.ForceOpaque=0 and restores on-track Epic 1
		{
			FScopedCvarInt ForceOpaqueCvar(TEXT("r.Lumen.HardwareRayTracing.HitLighting.ForceOpaque"), 1);
			if (ForceOpaqueCvar.Var)
			{
				FTourLookDev::SetShowroomHeroRendering(true);
				TestEqual(TEXT("Wave 2.3A (A1): Showroom sets HitLighting.ForceOpaque == 0"),
					ForceOpaqueCvar.Var->GetInt(), 0);
				FTourLookDev::SetShowroomHeroRendering(false);
				TestEqual(TEXT("Wave 2.3A (A1): Leaving Showroom restores on-track Epic HitLighting.ForceOpaque == 1"),
					ForceOpaqueCvar.Var->GetInt(), 1);
			}
		}
	}

	// =========================================================================
	// 7. Performance 2.3 Wave 2.3B Guardrails (Item 603):
	//    - C1: Dual STourInvalidationPanel tiered HUD caching (+0.0 MB VRAM, zero SRetainerWidget):
	//          fast-dynamic invalidations never repaint slow-rail; slow-rail dirty-key changes
	//          repaint slow-rail without repainting fast-dynamic; offscreen inline-prepass caches
	//          unchanged slow-rail frames and immediately repaints on dirty-key invalidation.
	//    - B2: DistantFar (>65 m) non-focus ATourCarBody wheel pose & hidden/distant MID suppression
	//          with immediate restore sync on return to DistantMid/HeroClose.
	// =========================================================================
	{
		// 7a. Zero SRetainerWidget contract in TourSlate.cpp (+0.0 MB RT pool / VRAM overhead)
		{
			FString SlateSrc;
			if (TestTrue(TEXT("Wave 2.3B (C1): Load Menu/TourSlate.cpp"),
				FFileHelper::LoadFileToString(SlateSrc, *(FPaths::ProjectDir() / TEXT("Source/UnrealTour/Menu/TourSlate.cpp")))))
			{
				TestFalse(TEXT("Wave 2.3B (C1): TourSlate.cpp never instantiates SRetainerWidget"),
					SlateSrc.Contains(TEXT("SNew(SRetainerWidget")) || SlateSrc.Contains(TEXT("SAssignNew(")) && SlateSrc.Contains(TEXT("SRetainerWidget)")));
				TestTrue(TEXT("Wave 2.3B (C1): TourSlate.cpp wires STourSlowRailLayer + DrawSlowRailHud + DrawFastDynamicHud"),
					SlateSrc.Contains(TEXT("STourSlowRailLayer"))
					&& SlateSrc.Contains(TEXT("DrawSlowRailHud"))
					&& SlateSrc.Contains(TEXT("DrawFastDynamicHud"))
					&& SlateSrc.Contains(TEXT("CaptureSlowHudDirtyKey")));
			}
		}

		// 7b. Tiered caching policy & dual STourInvalidationPanel isolation + offscreen inline-prepass
		TestFalse(TEXT("Wave 2.3B (C1): Default offscreen panel disables caching"),
			TourSlateInvalidation::ShouldAllowTieredPanelCaching(/*bRenderingOffScreen=*/true, /*bAllowOffscreenInlinePrepass=*/false));
		TestTrue(TEXT("Wave 2.3B (C1): Slow-rail offscreen inline-prepass panel keeps caching enabled"),
			TourSlateInvalidation::ShouldAllowTieredPanelCaching(/*bRenderingOffScreen=*/true, /*bAllowOffscreenInlinePrepass=*/true));
		TestTrue(TEXT("Wave 2.3B (C1): Visible-window panels keep caching enabled"),
			TourSlateInvalidation::ShouldAllowTieredPanelCaching(/*bRenderingOffScreen=*/false, /*bAllowOffscreenInlinePrepass=*/false));

		if (TestTrue(TEXT("Wave 2.3B (C1): Slate initialized for dual STourInvalidationPanel tests"), FSlateApplication::IsInitialized()))
		{
			class STourDualPanelProbeWidget final : public SCompoundWidget
			{
			public:
				SLATE_BEGIN_ARGS(STourDualPanelProbeWidget) {}
				SLATE_END_ARGS()
				void Construct(const FArguments&) { SetCanTick(false); }
				virtual int32 OnPaint(const FPaintArgs& Args, const FGeometry& Geo, const FSlateRect& Clip,
					FSlateWindowElementList& List, int32 LayerId, const FWidgetStyle& Style, bool bEnabled) const override
				{
					++PaintCount;
					LastPaintedToken = LiveToken;
					return LayerId + TourSlateInvalidation::DualHudSlowRailLayerSpan;
				}
				mutable int32 PaintCount = 0;
				mutable int32 LastPaintedToken = -1;
				int32 LiveToken = 0;
			};

			TSharedPtr<STourInvalidationPanel> SlowPanel;
			TSharedPtr<STourInvalidationPanel> FastPanel;
			TSharedPtr<STourDualPanelProbeWidget> SlowWidget;
			TSharedPtr<STourDualPanelProbeWidget> FastWidget;
			const TSharedRef<SScaleBox> DualLayer =
				SNew(SScaleBox).Stretch(EStretch::ScaleToFit)
				[
					SNew(SBox).WidthOverride(1600.f).HeightOverride(900.f)
					[
						SNew(SOverlay)
						+ SOverlay::Slot()
						[
							SAssignNew(SlowPanel, STourInvalidationPanel)
							[
								SAssignNew(SlowWidget, STourDualPanelProbeWidget)
							]
						]
						+ SOverlay::Slot()
						[
							SAssignNew(FastPanel, STourInvalidationPanel)
							[
								SAssignNew(FastWidget, STourDualPanelProbeWidget)
							]
						]
					]
				];
			DualLayer->SetVisibility(EVisibility::HitTestInvisible);
			SlowPanel->SetCanCache(true);
			FastPanel->SetCanCache(true);

			const FWidgetStyle Style;
			auto PaintVisibleDual = [&](double TimeS)
			{
				const FVector2f LogicalSize(1920.f, 1080.f);
				const TSharedRef<SWindow> Win = SNew(SWindow).ClientSize(FVector2D(LogicalSize.X, LogicalSize.Y)).CreateTitleBar(false);
				const FGeometry RootGeo = FGeometry::MakeRoot(LogicalSize, FSlateLayoutTransform(2.0f));
				const FSlateRect CullRect(0.f, 0.f, 3840.f, 2160.f);
				DualLayer->SlatePrepass(2.0f);
				FHittestGrid Grid;
				Grid.SetHittestArea(FVector2D::ZeroVector, FVector2D(3840.0, 2160.0));
				FPaintArgs Args(nullptr, Grid, FVector2D::ZeroVector, TimeS, 1.f / 120.f);
				FSlateWindowElementList List(Win);
				DualLayer->Paint(Args, RootGeo, CullRect, List, 0, Style, true);
			};

			// Warm up both sibling panels inside SScaleBox(ScaleToFit) at 4K 200% DPI.
			SlowWidget->LiveToken = 10;
			FastWidget->LiveToken = 100;
			for (int32 F = 0; F < 3; ++F)
			{
				PaintVisibleDual(1.0 + double(F) * 0.008);
			}
			const int32 SlowWarm = SlowWidget->PaintCount;
			const int32 FastWarm = FastWidget->PaintCount;
			TestEqual(TEXT("Wave 2.3B (C1): Slow rail warmed token 10"), SlowWidget->LastPaintedToken, 10);
			TestEqual(TEXT("Wave 2.3B (C1): Fast dynamic warmed token 100"), FastWidget->LastPaintedToken, 100);

			// 60 Hz fast-dynamic invalidation (speed/RPM/radar) MUST NOT repaint SlowRailPanel!
			for (int32 Step = 1; Step <= 4; ++Step)
			{
				FastWidget->LiveToken = 100 + Step;
				FastWidget->Invalidate(EInvalidateWidgetReason::Paint);
				PaintVisibleDual(1.1 + double(Step) * 0.016);
			}
			TestEqual(TEXT("Wave 2.3B (C1): 4 FastDynamic repaints trigger 0 SlowRail repaints"),
				SlowWidget->PaintCount, SlowWarm);
			TestEqual(TEXT("Wave 2.3B (C1): FastDynamic repainted all 4 times"),
				FastWidget->PaintCount, FastWarm + 4);
			TestEqual(TEXT("Wave 2.3B (C1): FastDynamic painted latest token 104"),
				FastWidget->LastPaintedToken, 104);

			// Dirty-key change on SlowRailPanel (standings/MFD/pause/results) MUST repaint SlowRail without repainting FastDynamic!
			SlowWidget->LiveToken = 20;
			SlowWidget->Invalidate(EInvalidateWidgetReason::Paint);
			PaintVisibleDual(1.25);
			TestEqual(TEXT("Wave 2.3B (C1): Dirty-key change repaints SlowRail immediately"),
				SlowWidget->PaintCount, SlowWarm + 1);
			TestEqual(TEXT("Wave 2.3B (C1): SlowRail painted updated token 20"),
				SlowWidget->LastPaintedToken, 20);
			TestEqual(TEXT("Wave 2.3B (C1): SlowRail invalidation does not spuriously repaint FastDynamic"),
				FastWidget->PaintCount, FastWarm + 4);

			// Offscreen inline-prepass contract: even with NO external SlatePrepass() call,
			// SlowPanel with SetAllowOffscreenInlinePrepass(true) caches static frames AND repaints on Invalidate(Paint).
			{
				TSharedPtr<STourInvalidationPanel> OffscreenSlowPanel;
				TSharedPtr<STourDualPanelProbeWidget> OffscreenSlowWidget;
				SAssignNew(OffscreenSlowPanel, STourInvalidationPanel)
				[
					SAssignNew(OffscreenSlowWidget, STourDualPanelProbeWidget)
				];
				OffscreenSlowPanel->SetAllowOffscreenInlinePrepass(true);
				OffscreenSlowPanel->SetCanCache(true);

				const TSharedRef<SWindow> OffWin = SNew(SWindow).ClientSize(FVector2D(1600.0, 900.0)).CreateTitleBar(false);
				const FGeometry OffGeo = FGeometry::MakeRoot(FVector2f(1600.f, 900.f), FSlateLayoutTransform(2.4f));
				const FSlateRect OffCull(0.f, 0.f, 3840.f, 2160.f);
				auto PaintOffscreenNoExternalPrepass = [&](double TimeS)
				{
					FHittestGrid Grid;
					Grid.SetHittestArea(FVector2D::ZeroVector, FVector2D(3840.0, 2160.0));
					FPaintArgs Args(nullptr, Grid, FVector2D::ZeroVector, TimeS, 1.f / 120.f);
					FSlateWindowElementList List(OffWin);
					OffscreenSlowPanel->Paint(Args, OffGeo, OffCull, List, 0, Style, true);
				};

				OffscreenSlowWidget->LiveToken = 7;
				PaintOffscreenNoExternalPrepass(2.000);
				PaintOffscreenNoExternalPrepass(2.008);
				const int32 OffSettled = OffscreenSlowWidget->PaintCount;
				TestTrue(TEXT("Wave 2.3B (C1): Offscreen inline-prepass warmed initial slow rail"), OffSettled >= 1);
				TestEqual(TEXT("Wave 2.3B (C1): Offscreen inline-prepass painted token 7"), OffscreenSlowWidget->LastPaintedToken, 7);

				// Next 5 static frames (no Invalidate) MUST hit fast-path cache (0 repaints)!
				for (int32 F = 0; F < 5; ++F)
				{
					PaintOffscreenNoExternalPrepass(2.016 + double(F) * 0.008);
				}
				TestEqual(TEXT("Wave 2.3B (C1): 5 unchanged offscreen frames hit fast-path cache (0 repaints)"),
					OffscreenSlowWidget->PaintCount, OffSettled);

				// Dirty-key invalidation repaints immediately on the very next offscreen frame!
				OffscreenSlowWidget->LiveToken = 99;
				OffscreenSlowWidget->Invalidate(EInvalidateWidgetReason::Paint);
				PaintOffscreenNoExternalPrepass(2.060);
				TestEqual(TEXT("Wave 2.3B (C1): Offscreen dirty-key invalidation repaints immediately"),
					OffscreenSlowWidget->PaintCount, OffSettled + 1);
				TestEqual(TEXT("Wave 2.3B (C1): Offscreen dirty-key invalidation captured updated token 99"),
					OffscreenSlowWidget->LastPaintedToken, 99);

				// Unchanged frame after update caches again!
				PaintOffscreenNoExternalPrepass(2.068);
				TestEqual(TEXT("Wave 2.3B (C1): Subsequent unchanged offscreen frame hits cache again"),
					OffscreenSlowWidget->PaintCount, OffSettled + 1);
			}
		}

		// 7c. Wave 2.3B (B2): DistantFar (>65 m) non-focus wheel pose & MID suppression + restore sync
		TestFalse(TEXT("Wave 2.3B (B2): HeroClose rival never skips wheel pose writes"),
			ATourCarBody::ShouldSkipDistantWheelPoseWrite(ATourCarBody::ERivalDetailTier::HeroClose, false, false));
		TestFalse(TEXT("Wave 2.3B (B2): DistantMid rival never skips wheel pose writes"),
			ATourCarBody::ShouldSkipDistantWheelPoseWrite(ATourCarBody::ERivalDetailTier::DistantMid, false, false));
		TestTrue(TEXT("Wave 2.3B (B2): DistantFar non-focus rival skips redundant wheel pose writes"),
			ATourCarBody::ShouldSkipDistantWheelPoseWrite(ATourCarBody::ERivalDetailTier::DistantFar, false, false));
		TestFalse(TEXT("Wave 2.3B (B2): Focus car never skips wheel pose writes even in DistantFar"),
			ATourCarBody::ShouldSkipDistantWheelPoseWrite(ATourCarBody::ERivalDetailTier::DistantFar, true, false));
		TestFalse(TEXT("Wave 2.3B (B2): Showroom car never skips wheel pose writes"),
			ATourCarBody::ShouldSkipDistantWheelPoseWrite(ATourCarBody::ERivalDetailTier::DistantFar, false, true));

		UWorld* TestWorld = UWorld::CreateWorld(EWorldType::Game, false);
		if (TestNotNull(TEXT("Wave 2.3B (B2): Create transient test world"), TestWorld))
		{
			const TourVehicleRegistry::FVehicleEntry* Gt3Entry = &TourVehicleRegistry::GetVehicleSpec(ETourVehicleId::HuracanGt3);
			if (TestNotNull(TEXT("Wave 2.3B (B2): Resolve HuracanGt3 spec"), Gt3Entry))
			{
				ATourCarBody* RivalGt3 = TestWorld->SpawnActorDeferred<ATourCarBody>(
					ATourCarBody::StaticClass(), FTransform::Identity, nullptr, nullptr,
					ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
				if (TestNotNull(TEXT("Wave 2.3B (B2): Spawn transient GT3 rival"), RivalGt3))
				{
					RivalGt3->SetRequestedVehicle(Gt3Entry);
					RivalGt3->SetShowroomHeroLOD(false);
					RivalGt3->FinishSpawning(FTransform::Identity);
					RivalGt3->DispatchBeginPlay();

					const FVector BaseHub = RivalGt3->Layout().Hub(0);
					RivalGt3->SetWheelPose(0, 5.f, 20.f, BaseHub);
					UStaticMeshComponent* Wheel0 = RivalGt3->GetStaticWheelComponent(0);
					if (TestNotNull(TEXT("Wave 2.3B (B2): StaticWheel[0] present"), Wheel0))
					{
						const FVector LocBeforeFar = Wheel0->GetRelativeLocation();
						RivalGt3->SetDetailTierForTest(ATourCarBody::ERivalDetailTier::DistantFar);
						const uint64 PoseSkipsBefore = RivalGt3->GetSkippedDistantWheelPoseWrites();
						const uint64 MidSkipsBefore = RivalGt3->GetSkippedHiddenOrDistantWheelMidWrites();

						const FVector ShiftedHub = BaseHub + FVector(0.0, 0.0, 4.5);
						RivalGt3->SetWheelPose(0, 12.f, 95.f, ShiftedHub);
						RivalGt3->SetWheelSpinSpeed(0, 68.f);
						RivalGt3->SetBrakeDiscTempC(0, 620.f);

						TestEqual(TEXT("Wave 2.3B (B2): DistantFar SetWheelPose increments skip counter"),
							RivalGt3->GetSkippedDistantWheelPoseWrites(), PoseSkipsBefore + 1);
						TestTrue(TEXT("Wave 2.3B (B2): DistantFar StaticWheel relative location held until tier return"),
							Wheel0->GetRelativeLocation().Equals(LocBeforeFar, 1.e-3));
						TestTrue(TEXT("Wave 2.3B (B2): DistantFar wheel & hidden blur-disc MID writes suppressed"),
							RivalGt3->GetSkippedHiddenOrDistantWheelMidWrites() > MidSkipsBefore);

						// Returning to DistantMid immediately flushes cached wheel pose (zero pop).
						RivalGt3->SetDetailTierForTest(ATourCarBody::ERivalDetailTier::DistantMid);
						TestTrue(TEXT("Wave 2.3B (B2): Returning from DistantFar immediately syncs StaticWheel[0] to latest hub"),
							Wheel0->GetRelativeLocation().Equals(ShiftedHub, 1.e-3));
					}
				}
			}
			TestWorld->DestroyWorld(false);
		}
	}

	// =========================================================================
	// 8. Performance 2.4 Guardrails (Item 621 — Option 1):
	//    - 2.4-A: Constrained8GB sets r.VolumetricRenderTarget.Mode=1 (-90.0 MB 4K RT Pool)
	//             and TargetRenderTargetPoolPeakMB <= 1350; 12/16 GB+ keep Mode=0.
	//    - 2.4-B: HeavyRain LumenReflections ablation rejected lossy CVar cuts (SSIM < 0.992),
	//             preserving Constrained8GB 0.30f and 12/16 GB+ 0.36f/0.45f intact.
	//    - 2.4-C: Suzuka Ferris Wheel near-range 30 Hz cadence throttle (first tick updates
	//             immediately; subsequent sub-33.3 ms ticks skip redundant transform churn;
	//             accumulated >= 1/30 s updates cleanly with zero proxy rebuilds).
	// =========================================================================
	{
		using namespace TourVramBudget;

		// 8a. 8 GB VolumetricRenderTarget.Mode & TargetRenderTargetPoolPeakMB contracts
		TestEqual(TEXT("Perf 2.4 (A): <=8GB resolves VolumetricRenderTarget.Mode == 1 (direct half-res)"),
			ResolveEffectiveVolumetricRenderTargetMode(VolumetricRenderTargetModeReconstructHalfRes, ETourVramTier::Constrained8GB),
			VolumetricRenderTargetModeDirectHalfRes);
		TestEqual(TEXT("Perf 2.4 (A): 12GB preserves VolumetricRenderTarget.Mode == 0"),
			ResolveEffectiveVolumetricRenderTargetMode(VolumetricRenderTargetModeReconstructHalfRes, ETourVramTier::Standard12GB),
			VolumetricRenderTargetModeReconstructHalfRes);
		TestEqual(TEXT("Perf 2.4 (A): 16GB+ preserves VolumetricRenderTarget.Mode == 0"),
			ResolveEffectiveVolumetricRenderTargetMode(VolumetricRenderTargetModeReconstructHalfRes, ETourVramTier::High16GBPlus),
			VolumetricRenderTargetModeReconstructHalfRes);
		TestTrue(TEXT("Perf 2.4 (A): <=8GB TargetRenderTargetPoolPeakMB <= 1350"),
			GetBudgetForTier(ETourVramTier::Constrained8GB).TargetRenderTargetPoolPeakMB <= 1350);

		// Live CVar application & restore for r.VolumetricRenderTarget.Mode
		{
			FScopedCvarInt VrtModeCvar(TEXT("r.VolumetricRenderTarget.Mode"), 0);
			FScopedCvarInt VsmPagesCvar(TEXT("r.Shadow.Virtual.MaxPhysicalPages"), 4096);
			FScopedCvarInt TsrHistCvar(TEXT("r.TSR.History.ScreenPercentage"), 150);
			FScopedCvarInt LumenAtlasCvar(TEXT("r.LumenScene.SurfaceCache.AtlasSize"), 4096);
			FScopedCvarInt StreamPoolCvar(TEXT("r.Streaming.PoolSize"), 2048);
			FScopedCvarInt RtPoolMinCvar(TEXT("r.RenderTargetPoolMin"), 1000);
			if (VrtModeCvar.Var)
			{
				SetTestOverride(true, ETourVramTier::Constrained8GB, 8192);
				RefreshAndApplyActiveBudget(/*bInShowroom=*/false, /*bDlssActive=*/false, /*bLogSummary=*/false);
				TestEqual(TEXT("Perf 2.4 (A): <=8GB live CVar applies r.VolumetricRenderTarget.Mode == 1"),
					VrtModeCvar.Var->GetInt(), VolumetricRenderTargetModeDirectHalfRes);

				SetTestOverride(true, ETourVramTier::High16GBPlus, 16384);
				RefreshAndApplyActiveBudget(/*bInShowroom=*/false, /*bDlssActive=*/false, /*bLogSummary=*/false);
				TestEqual(TEXT("Perf 2.4 (A): 16GB+ live CVar restores r.VolumetricRenderTarget.Mode == 0"),
					VrtModeCvar.Var->GetInt(), VolumetricRenderTargetModeReconstructHalfRes);

				SetTestOverride(false);
			}
		}

		// 8b. Suzuka Ferris Wheel 30 Hz near-range cadence throttle contract
		if (UWorld* TrackWorld = UWorld::CreateWorld(EWorldType::None, false))
		{
			ATourTrack* Track = TrackWorld->SpawnActorDeferred<ATourTrack>(
				ATourTrack::StaticClass(), FTransform::Identity, nullptr, nullptr,
				ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
			if (TestNotNull(TEXT("Perf 2.4 (C): Spawn transient ATourTrack for Ferris 30Hz test"), Track))
			{
				Track->SetDeferGeometryBuild(true);
				Track->FinishSpawning(FTransform::Identity);

				const FTransform HubXf(FRotator::ZeroRotator, FVector(10000.0, 20000.0, 4100.0), FVector::OneVector);
				auto* Rotor = NewObject<UStaticMeshComponent>(Track, TEXT("Perf24FerrisRotor"));
				Rotor->SetMobility(EComponentMobility::Movable);
				Rotor->SetWorldTransform(HubXf);
				Rotor->RegisterComponent();

				TArray<UStaticMeshComponent*> Buckets;
				constexpr int32 BucketCount = 5;
				constexpr int32 GondolaCount = 28;
				constexpr int32 Pattern[10] = { 0, 1, 0, 2, 0, 1, 3, 0, 4, 1 };
				Buckets.Reserve(BucketCount);
				for (int32 B = 0; B < BucketCount; ++B)
				{
					auto* BucketISM = NewObject<UInstancedStaticMeshComponent>(
						Track, *FString::Printf(TEXT("Perf24FerrisBucket_%d"), B));
					BucketISM->SetMobility(EComponentMobility::Movable);
					TArray<FTransform> InitXforms;
					for (int32 S = 0; S < GondolaCount; ++S)
					{
						if (Pattern[S % 10] == B)
						{
							const double A = UE_DOUBLE_TWO_PI * double(S) / double(GondolaCount);
							InitXforms.Emplace(HubXf.GetRotation(),
								HubXf.GetLocation() + FVector(FMath::Cos(A) * 2500.0, 0.0, FMath::Sin(A) * 2500.0),
								FVector::OneVector);
						}
					}
					BucketISM->AddInstances(InitXforms, false, true, false);
					BucketISM->RegisterComponent();
					Buckets.Add(BucketISM);
				}

				Track->RegisterSuzukaFerrisWheel(Rotor, HubXf, MoveTemp(Buckets));
				TrackWorld->SendAllEndOfFrameUpdates();

				// Tick 1 (10 ms): first tick always updates immediately.
				Track->Tick(0.010f);
				const FQuat RotAfterTick1 = Rotor->GetComponentQuat();
				TestFalse(TEXT("Perf 2.4 (C): First Ferris tick updates rotor immediately"),
					RotAfterTick1.Equals(HubXf.GetRotation(), 1.e-6));

				// Tick 2 (+10 ms = 10 ms < 33.33 ms): throttled, rotor transform stays steady.
				Track->Tick(0.010f);
				const FQuat RotAfterTick2 = Rotor->GetComponentQuat();
				TestTrue(TEXT("Perf 2.4 (C): Sub-33.3ms Ferris tick skips redundant rotor/gondola update"),
					RotAfterTick2.Equals(RotAfterTick1, 1.e-6));

				// Tick 3 (+25 ms -> 35 ms >= 33.33 ms): advances cleanly on 30 Hz cadence.
				Track->Tick(0.025f);
				const FQuat RotAfterTick3 = Rotor->GetComponentQuat();
				TestFalse(TEXT("Perf 2.4 (C): Ferris rotor advances cleanly once 30 Hz interval elapses"),
					RotAfterTick3.Equals(RotAfterTick2, 1.e-6));
			}
			TrackWorld->DestroyWorld(false);
		}
	}

	return !HasAnyErrors();
}

#endif
