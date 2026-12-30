#include "TourVramBudget.h"

#include "DynamicRHI.h"
#include "HAL/IConsoleManager.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/Parse.h"

#if PLATFORM_WINDOWS
#include "Windows/AllowWindowsPlatformTypes.h"
#include <d3d12.h>
#include <dxgi1_4.h>
#include "Windows/HideWindowsPlatformTypes.h"
#endif

namespace TourVramBudget
{
namespace
{
	TAutoConsoleVariable<int32> CVarTourVramOverrideMB(
		TEXT("tour.Perf.VramOverrideMB"),
		0,
		TEXT("Deterministic dedicated VRAM override in MiB for VRAM tiering (0 = auto-detect DXGI hardware, e.g. 8192 = simulate 8 GB GPU)."),
		ECVF_Default);

	TAutoConsoleVariable<FString> CVarTourVramTier(
		TEXT("tour.Perf.VramTier"),
		TEXT("auto"),
		TEXT("Deterministic VRAM tier override: auto | 8gb | 12gb | 16gb."),
		ECVF_Default);

	FTourVramProbeResult GActiveProfile;
	bool GProfileInitialized = false;
	bool GCurrentInShowroom = false;
	bool GCurrentDlssActive = false;
	bool GTestOverrideEnabled = false;
	ETourVramTier GTestOverrideTier = ETourVramTier::High16GBPlus;
	int32 GTestOverrideMB = 0;

	bool GSinkRegistered = false;
	bool GApplyingCaps = false;
	int32 GLastSgShadow = -1;
	int32 GLastSgAA = -1;
	int32 GLastSgGI = -1;
	int32 GLastSgTex = -1;
	int32 GLastSgRefl = -1;
	int32 GLastSgPP = -1;
	int32 GLastOverrideMB = 0;
	FString GLastOverrideTier;

	FString MakeScalabilitySection(const TCHAR* Group, int32 Level)
	{
		return (Level >= 4)
			? FString::Printf(TEXT("%s@Cine"), Group)
			: FString::Printf(TEXT("%s@%d"), Group, FMath::Clamp(Level, 0, 3));
	}

	bool CanModifyScalabilityCvar(const IConsoleVariable* Var)
	{
		return Var && ((Var->GetFlags() & ECVF_SetByMask) <= ECVF_SetByScalability);
	}

	bool CanModifyCodeCvar(const IConsoleVariable* Var)
	{
		return Var && ((Var->GetFlags() & ECVF_SetByMask) <= ECVF_SetByCode);
	}

	int32 ReadScalabilityInt(const TCHAR* Group, int32 Level, const TCHAR* Key, int32 Fallback)
	{
		int32 Out = Fallback;
		if (GConfig)
		{
			const FString Section = MakeScalabilitySection(Group, Level);
			GConfig->GetInt(*Section, Key, Out, GScalabilityIni);
		}
		return Out;
	}

	float ReadScalabilityFloat(const TCHAR* Group, int32 Level, const TCHAR* Key, float Fallback)
	{
		float Out = Fallback;
		if (GConfig)
		{
			const FString Section = MakeScalabilitySection(Group, Level);
			GConfig->GetFloat(*Section, Key, Out, GScalabilityIni);
		}
		return Out;
	}

	void OnScalabilityOrBudgetSink()
	{
		if (GApplyingCaps || !GProfileInitialized || GIsAutomationTesting)
		{
			return;
		}
		IConsoleManager& Console = IConsoleManager::Get();
		static const IConsoleVariable* SgShadow = Console.FindConsoleVariable(TEXT("sg.ShadowQuality"));
		static const IConsoleVariable* SgAA = Console.FindConsoleVariable(TEXT("sg.AntiAliasingQuality"));
		static const IConsoleVariable* SgGI = Console.FindConsoleVariable(TEXT("sg.GlobalIlluminationQuality"));
		static const IConsoleVariable* SgTex = Console.FindConsoleVariable(TEXT("sg.TextureQuality"));
		static const IConsoleVariable* SgRefl = Console.FindConsoleVariable(TEXT("sg.ReflectionQuality"));
		static const IConsoleVariable* SgPP = Console.FindConsoleVariable(TEXT("sg.PostProcessQuality"));

		const int32 CurShadow = SgShadow ? FMath::Clamp(SgShadow->GetInt(), 0, 4) : 3;
		const int32 CurAA = SgAA ? FMath::Clamp(SgAA->GetInt(), 0, 4) : 3;
		const int32 CurGI = SgGI ? FMath::Clamp(SgGI->GetInt(), 0, 4) : 3;
		const int32 CurTex = SgTex ? FMath::Clamp(SgTex->GetInt(), 0, 4) : 3;
		const int32 CurRefl = SgRefl ? FMath::Clamp(SgRefl->GetInt(), 0, 4) : 3;
		const int32 CurPP = SgPP ? FMath::Clamp(SgPP->GetInt(), 0, 4) : 3;
		const int32 CurOvMB = CVarTourVramOverrideMB.GetValueOnGameThread();
		const FString CurOvTier = CVarTourVramTier.GetValueOnGameThread();

		const bool bOverrideChanged = (CurOvMB != GLastOverrideMB) || !CurOvTier.Equals(GLastOverrideTier, ESearchCase::IgnoreCase);
		const bool bSgChanged = (CurShadow != GLastSgShadow) || (CurAA != GLastSgAA) || (CurGI != GLastSgGI)
			|| (CurTex != GLastSgTex) || (CurRefl != GLastSgRefl) || (CurPP != GLastSgPP);

		bool bCapDrifted = false;
		if (!bOverrideChanged && !bSgChanged)
		{
			const ETourVramTier ActiveTier = GActiveProfile.ResolvedTier;
			const FTourVramTierBudget B = GetBudgetForTier(ActiveTier);
			const int32 MaxVsm = GCurrentInShowroom ? FMath::Min(B.MaxVsmPhysicalPages, ShowroomVsmMaxPhysicalPages) : B.MaxVsmPhysicalPages;
			int32 MaxTsr = B.MaxTsrHistoryScreenPercentage;
			if (GCurrentInShowroom) MaxTsr = FMath::Min(MaxTsr, ShowroomTsrHistoryScreenPercentage);
			if (GCurrentDlssActive) MaxTsr = FMath::Min(MaxTsr, 100);

			static const IConsoleVariable* VsmPagesVar = Console.FindConsoleVariable(TEXT("r.Shadow.Virtual.MaxPhysicalPages"));
			static const IConsoleVariable* TsrHistVar = Console.FindConsoleVariable(TEXT("r.TSR.History.ScreenPercentage"));
			static const IConsoleVariable* LumenAtlasVar = Console.FindConsoleVariable(TEXT("r.LumenScene.SurfaceCache.AtlasSize"));
			static const IConsoleVariable* StreamPoolVar = Console.FindConsoleVariable(TEXT("r.Streaming.PoolSize"));
			static const IConsoleVariable* NanitePoolVar = Console.FindConsoleVariable(TEXT("r.Nanite.Streaming.StreamingPoolSize"));
			static const IConsoleVariable* LumenRoughVar = Console.FindConsoleVariable(TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp"));
			static const IConsoleVariable* DofQualVar = Console.FindConsoleVariable(TEXT("r.DepthOfFieldQuality"));
			static const IConsoleVariable* LightShaftVar = Console.FindConsoleVariable(TEXT("r.LightShaftQuality"));
			static const IConsoleVariable* VrtModeVar = Console.FindConsoleVariable(TEXT("r.VolumetricRenderTarget.Mode"));

			if (VsmPagesVar)
				bCapDrifted |= (CanModifyScalabilityCvar(VsmPagesVar) && VsmPagesVar->GetInt() > MaxVsm);
			if (TsrHistVar)
				bCapDrifted |= (CanModifyScalabilityCvar(TsrHistVar) && TsrHistVar->GetInt() > MaxTsr);
			if (LumenAtlasVar)
				bCapDrifted |= (CanModifyScalabilityCvar(LumenAtlasVar) && LumenAtlasVar->GetInt() > B.MaxLumenSurfaceCacheAtlasSize);
			if (StreamPoolVar)
				bCapDrifted |= (CanModifyCodeCvar(StreamPoolVar) && StreamPoolVar->GetInt() > B.MaxStreamingPoolSizeMB);
			if (NanitePoolVar)
				bCapDrifted |= (CanModifyCodeCvar(NanitePoolVar) && NanitePoolVar->GetInt() > B.MaxNaniteStreamingPoolSizeMB);
			if (LumenRoughVar && !GCurrentInShowroom)
				bCapDrifted |= (CanModifyScalabilityCvar(LumenRoughVar) && LumenRoughVar->GetFloat() > B.MaxLumenReflectionsRoughnessClamp + 1.e-4f);
			if (DofQualVar)
				bCapDrifted |= (CanModifyScalabilityCvar(DofQualVar) && DofQualVar->GetInt() > B.MaxDepthOfFieldQuality);
			if (LightShaftVar)
				bCapDrifted |= (CanModifyScalabilityCvar(LightShaftVar) && LightShaftVar->GetInt() > B.MaxLightShaftQuality);
			if (VrtModeVar && B.VolumetricRenderTargetMode != VolumetricRenderTargetModeReconstructHalfRes)
				bCapDrifted |= (CanModifyScalabilityCvar(VrtModeVar) && VrtModeVar->GetInt() != B.VolumetricRenderTargetMode);
		}

		if (bOverrideChanged)
		{
			RefreshAndApplyActiveBudget(GCurrentInShowroom, GCurrentDlssActive, true);
		}
		else if (bSgChanged || bCapDrifted)
		{
			ReapplyCurrentScalabilityCaps(GCurrentInShowroom, GCurrentDlssActive);
		}
	}

	void EnsureSinkRegistered()
	{
		if (!GSinkRegistered)
		{
			GSinkRegistered = true;
			IConsoleManager::Get().RegisterConsoleVariableSink_Handle(
				FConsoleCommandDelegate::CreateStatic(&OnScalabilityOrBudgetSink));
		}
	}
} // namespace

ETourVramTier ClassifyDedicatedVramMB(int32 DedicatedVramMB)
{
	if (DedicatedVramMB <= 0)
	{
		return ETourVramTier::High16GBPlus;
	}
	if (DedicatedVramMB <= Constrained8GBMaxMB)
	{
		return ETourVramTier::Constrained8GB;
	}
	if (DedicatedVramMB <= Standard12GBMaxMB)
	{
		return ETourVramTier::Standard12GB;
	}
	return ETourVramTier::High16GBPlus;
}

bool TryParseVramTier(const FString& Text, ETourVramTier& OutTier)
{
	const FString Key = Text.TrimStartAndEnd().ToLower();
	if (Key == TEXT("8gb") || Key == TEXT("8") || Key == TEXT("low") || Key == TEXT("constrained") || Key == TEXT("constrained8gb"))
	{
		OutTier = ETourVramTier::Constrained8GB;
		return true;
	}
	if (Key == TEXT("12gb") || Key == TEXT("12") || Key == TEXT("medium") || Key == TEXT("med") || Key == TEXT("standard") || Key == TEXT("standard12gb"))
	{
		OutTier = ETourVramTier::Standard12GB;
		return true;
	}
	if (Key == TEXT("16gb") || Key == TEXT("16") || Key == TEXT("high") || Key == TEXT("full") || Key == TEXT("high16gbplus"))
	{
		OutTier = ETourVramTier::High16GBPlus;
		return true;
	}
	return false;
}

const TCHAR* VramTierName(ETourVramTier Tier)
{
	switch (Tier)
	{
	case ETourVramTier::Constrained8GB: return TEXT("Constrained8GB");
	case ETourVramTier::Standard12GB:   return TEXT("Standard12GB");
	case ETourVramTier::High16GBPlus:
	default:                            return TEXT("High16GBPlus");
	}
}

FTourVramTierBudget GetBudgetForTier(ETourVramTier Tier)
{
	FTourVramTierBudget Out;
	Out.Tier = Tier;
	switch (Tier)
	{
	case ETourVramTier::Constrained8GB:
		Out.MaxTsrHistoryScreenPercentage = 100;
		Out.MaxVsmPhysicalPages = 2048;
		// Perf 2.3 Wave 2.3A (A3): 2048^2 Lumen SurfaceCache saves ~112 MB RT Pool vs 3072^2.
		// Perf 2.4 (Item 621): VolumetricRenderTargetMode=1 skips 6x half-res cloud reconstruction/secondary RTs
		// (-90.0 MB 4K RT Pool -> 1310.7 MB Chase/TV Rain & 1447.1 MB Showroom 8 GB); keep 0.30f reflection clamp
		// so combined 8 GB Rain SSIM stays strictly >= 0.992.
		Out.MaxLumenSurfaceCacheAtlasSize = 2048;
		Out.MaxStreamingPoolSizeMB = 1024;
		Out.MaxStreamingTempMemoryMB = 12;
		Out.RenderTargetPoolMinMB = 512;
		Out.TargetRenderTargetPoolPeakMB = 1350;
		Out.MaxNaniteStreamingPoolSizeMB = 256;
		Out.MaxNanitePendingPages = 64;
		Out.GroundMaskMaxResolution = 1024;
		Out.MaxLumenReflectionsRoughnessClamp = Constrained8GBMaxReflectionRoughness;
		Out.MaxDepthOfFieldQuality = 0;
		Out.MaxLightShaftQuality = 0;
		Out.bAllowAnisotropicMaterials = false;
		Out.VolumetricRenderTargetMode = VolumetricRenderTargetModeDirectHalfRes;
		break;
	case ETourVramTier::Standard12GB:
		Out.MaxTsrHistoryScreenPercentage = 125;
		Out.MaxVsmPhysicalPages = 3072;
		Out.MaxLumenSurfaceCacheAtlasSize = 3584;
		Out.MaxStreamingPoolSizeMB = 1536;
		Out.MaxStreamingTempMemoryMB = 16;
		Out.RenderTargetPoolMinMB = 768;
		Out.TargetRenderTargetPoolPeakMB = 1850;
		Out.MaxNaniteStreamingPoolSizeMB = 384;
		Out.MaxNanitePendingPages = 96;
		Out.GroundMaskMaxResolution = 2048;
		Out.MaxLumenReflectionsRoughnessClamp = 0.36f;
		Out.MaxDepthOfFieldQuality = 2;
		Out.MaxLightShaftQuality = 1;
		Out.bAllowAnisotropicMaterials = true;
		break;
	case ETourVramTier::High16GBPlus:
	default:
		Out.MaxTsrHistoryScreenPercentage = 150;
		Out.MaxVsmPhysicalPages = 4096;
		Out.MaxLumenSurfaceCacheAtlasSize = 4096;
		Out.MaxStreamingPoolSizeMB = 2048;
		Out.MaxStreamingTempMemoryMB = 16;
		Out.RenderTargetPoolMinMB = 1000;
		Out.TargetRenderTargetPoolPeakMB = 2100;
		Out.MaxNaniteStreamingPoolSizeMB = 512;
		Out.MaxNanitePendingPages = 128;
		Out.GroundMaskMaxResolution = 2048;
		Out.MaxLumenReflectionsRoughnessClamp = 0.45f;
		Out.MaxDepthOfFieldQuality = 4;
		Out.MaxLightShaftQuality = 1;
		Out.bAllowAnisotropicMaterials = true;
		break;
	}
	return Out;
}

FTourVramProbeResult ResolveVramProfile(
	const TCHAR* CommandLine,
	int32 DetectedDedicatedVramMB,
	int32 DetectedLocalBudgetMB,
	const FString& AdapterName,
	int32 CVarOverrideMB,
	const FString& CVarOverrideTier)
{
	FTourVramProbeResult Out;
	Out.DetectedDedicatedVramMB = FMath::Max(0, DetectedDedicatedVramMB);
	Out.DetectedLocalBudgetMB = FMath::Max(0, DetectedLocalBudgetMB);
	Out.EffectiveVramMB = Out.DetectedDedicatedVramMB;
	Out.bDetectedHardware = (Out.DetectedDedicatedVramMB > 0);
	Out.AdapterName = AdapterName;
	Out.ResolvedTier = ClassifyDedicatedVramMB(Out.DetectedDedicatedVramMB);

	const TCHAR* Stream = CommandLine ? CommandLine : TEXT("");

	// Priority 1a: Explicit CLI -TourVramTier=8gb|12gb|16gb
	FString CliTierStr;
	if (FParse::Value(Stream, TEXT("TourVramTier="), CliTierStr) && !CliTierStr.IsEmpty())
	{
		ETourVramTier ParsedTier = ETourVramTier::High16GBPlus;
		if (TryParseVramTier(CliTierStr, ParsedTier))
		{
			Out.ResolvedTier = ParsedTier;
			Out.bOverrideActive = true;
			Out.OverrideSource = FString::Printf(TEXT("CLI:TourVramTier=%s"), *CliTierStr);
			if (ParsedTier == ETourVramTier::Constrained8GB) Out.EffectiveVramMB = 8192;
			else if (ParsedTier == ETourVramTier::Standard12GB) Out.EffectiveVramMB = 12288;
			else Out.EffectiveVramMB = FMath::Max(Out.DetectedDedicatedVramMB, 16384);
			return Out;
		}
	}

	// Priority 1b: Explicit CLI -TourVramBudgetMB=<int>
	int32 CliVramMB = 0;
	if (FParse::Value(Stream, TEXT("TourVramBudgetMB="), CliVramMB) && CliVramMB > 0)
	{
		Out.EffectiveVramMB = FMath::Clamp(CliVramMB, 2048, 65536);
		Out.ResolvedTier = ClassifyDedicatedVramMB(Out.EffectiveVramMB);
		Out.bOverrideActive = true;
		Out.OverrideSource = FString::Printf(TEXT("CLI:TourVramBudgetMB=%d"), Out.EffectiveVramMB);
		return Out;
	}

	// Priority 2a: Runtime CVar tour.Perf.VramTier
	if (!CVarOverrideTier.IsEmpty() && !CVarOverrideTier.TrimStartAndEnd().Equals(TEXT("auto"), ESearchCase::IgnoreCase))
	{
		ETourVramTier ParsedTier = ETourVramTier::High16GBPlus;
		if (TryParseVramTier(CVarOverrideTier, ParsedTier))
		{
			Out.ResolvedTier = ParsedTier;
			Out.bOverrideActive = true;
			Out.OverrideSource = FString::Printf(TEXT("CVar:tour.Perf.VramTier=%s"), *CVarOverrideTier.TrimStartAndEnd());
			if (ParsedTier == ETourVramTier::Constrained8GB) Out.EffectiveVramMB = 8192;
			else if (ParsedTier == ETourVramTier::Standard12GB) Out.EffectiveVramMB = 12288;
			else Out.EffectiveVramMB = FMath::Max(Out.DetectedDedicatedVramMB, 16384);
			return Out;
		}
	}

	// Priority 2b: Runtime CVar tour.Perf.VramOverrideMB
	if (CVarOverrideMB > 0)
	{
		Out.EffectiveVramMB = FMath::Clamp(CVarOverrideMB, 2048, 65536);
		Out.ResolvedTier = ClassifyDedicatedVramMB(Out.EffectiveVramMB);
		Out.bOverrideActive = true;
		Out.OverrideSource = FString::Printf(TEXT("CVar:tour.Perf.VramOverrideMB=%d"), Out.EffectiveVramMB);
		return Out;
	}

	return Out;
}

int32 ResolveEffectiveVsmPhysicalPages(int32 ScalabilityPages, ETourVramTier Tier, bool bInShowroom)
{
	const FTourVramTierBudget Budget = GetBudgetForTier(Tier);
	int32 Effective = FMath::Min(FMath::Max(512, ScalabilityPages), Budget.MaxVsmPhysicalPages);
	if (bInShowroom)
	{
		Effective = FMath::Min(Effective, ShowroomVsmMaxPhysicalPages);
	}
	return Effective;
}

int32 ResolveEffectiveTsrHistoryScreenPercentage(
	int32 ScalabilityHistoryPct, ETourVramTier Tier, bool bInShowroom, bool bDlssActive)
{
	const FTourVramTierBudget Budget = GetBudgetForTier(Tier);
	int32 Effective = FMath::Min(FMath::Clamp(ScalabilityHistoryPct, 100, 200), Budget.MaxTsrHistoryScreenPercentage);
	if (bInShowroom)
	{
		Effective = FMath::Min(Effective, ShowroomTsrHistoryScreenPercentage);
	}
	if (bDlssActive)
	{
		// When DLSS replaces TSR as the primary temporal upscaler, avoid over-allocating
		// 150% (5760x3240) TSR history buffers on fallback or mode switches.
		Effective = FMath::Min(Effective, 100);
	}
	return Effective;
}

int32 ResolveEffectiveLumenSurfaceCacheAtlasSize(int32 ScalabilityAtlasSize, ETourVramTier Tier)
{
	const FTourVramTierBudget Budget = GetBudgetForTier(Tier);
	return FMath::Min(FMath::Max(1024, ScalabilityAtlasSize), Budget.MaxLumenSurfaceCacheAtlasSize);
}

int32 ResolveEffectiveStreamingPoolSizeMB(int32 ScalabilityPoolMB, ETourVramTier Tier)
{
	const FTourVramTierBudget Budget = GetBudgetForTier(Tier);
	return FMath::Min(FMath::Max(256, ScalabilityPoolMB), Budget.MaxStreamingPoolSizeMB);
}

int32 ResolveEffectiveNaniteStreamingPoolSizeMB(int32 BasePoolMB, ETourVramTier Tier)
{
	const FTourVramTierBudget Budget = GetBudgetForTier(Tier);
	return FMath::Min(FMath::Max(128, BasePoolMB), Budget.MaxNaniteStreamingPoolSizeMB);
}

int32 ResolveGroundMaskMaxResolution(ETourVramTier Tier)
{
	return GetBudgetForTier(Tier).GroundMaskMaxResolution;
}

float ResolveEffectiveLumenReflectionMaxRoughness(
	float ScalabilityClamp, ETourVramTier Tier, bool bInShowroom)
{
	const FTourVramTierBudget Budget = GetBudgetForTier(Tier);
	const float Clamped = FMath::Min(FMath::Clamp(ScalabilityClamp, 0.0f, 1.0f), Budget.MaxLumenReflectionsRoughnessClamp);
	if (bInShowroom)
	{
		// Preserve Showroom hero clearcoat/glass/honed floor reflection threshold (0.28f).
		constexpr float ShowroomFloor = 0.28f;
		return FMath::Max(Clamped, ShowroomFloor);
	}
	return Clamped;
}

int32 ResolveEffectiveDepthOfFieldQuality(int32 ScalabilityQuality, ETourVramTier Tier)
{
	const FTourVramTierBudget Budget = GetBudgetForTier(Tier);
	return FMath::Min(FMath::Clamp(ScalabilityQuality, 0, 4), Budget.MaxDepthOfFieldQuality);
}

int32 ResolveEffectiveLightShaftQuality(int32 ScalabilityQuality, ETourVramTier Tier)
{
	const FTourVramTierBudget Budget = GetBudgetForTier(Tier);
	return FMath::Min(FMath::Clamp(ScalabilityQuality, 0, 1), Budget.MaxLightShaftQuality);
}

int32 ResolveEffectiveVolumetricRenderTargetMode(int32 BaseMode, ETourVramTier Tier)
{
	const FTourVramTierBudget Budget = GetBudgetForTier(Tier);
	if (Budget.VolumetricRenderTargetMode != VolumetricRenderTargetModeReconstructHalfRes)
	{
		return Budget.VolumetricRenderTargetMode;
	}
	return FMath::Clamp(BaseMode, 0, 3);
}

bool DoesTierAllowAnisotropicMaterials(ETourVramTier Tier)
{
	return GetBudgetForTier(Tier).bAllowAnisotropicMaterials;
}

bool DoesActiveTierAllowAnisotropicMaterials()
{
	return DoesTierAllowAnisotropicMaterials(GetActiveProfile().ResolvedTier);
}

bool DoesActiveTierAllowTelephotoDof()
{
	return GetBudgetForTier(GetActiveProfile().ResolvedTier).MaxDepthOfFieldQuality > 0;
}

bool QueryHardwareDedicatedVram(int32& OutDedicatedVramMB, int32& OutLocalBudgetMB, FString& OutAdapterName)
{
	OutDedicatedVramMB = 0;
	OutLocalBudgetMB = 0;
	OutAdapterName.Reset();

	if (GUsingNullRHI)
	{
		return false;
	}

#if PLATFORM_WINDOWS
	LUID ActiveLuid = {0, 0};
	bool bHasLuid = false;
	if (GDynamicRHI && RHIGetInterfaceType() == ERHIInterfaceType::D3D12)
	{
		if (ID3D12Device* Device = static_cast<ID3D12Device*>(GDynamicRHI->RHIGetNativeDevice()))
		{
			ActiveLuid = Device->GetAdapterLuid();
			bHasLuid = (ActiveLuid.LowPart != 0 || ActiveLuid.HighPart != 0);
		}
	}

	IDXGIFactory4* Factory4 = nullptr;
	if (FAILED(CreateDXGIFactory1(IID_PPV_ARGS(&Factory4))) || !Factory4)
	{
		return false;
	}

	IDXGIAdapter3* Adapter3 = nullptr;
	DXGI_ADAPTER_DESC1 Desc = {};
	bool bFound = false;

	if (bHasLuid)
	{
		if (SUCCEEDED(Factory4->EnumAdapterByLuid(ActiveLuid, IID_PPV_ARGS(&Adapter3))) && Adapter3)
		{
			bFound = SUCCEEDED(Adapter3->GetDesc1(&Desc));
		}
	}

	if (!bFound)
	{
		IDXGIAdapter1* Candidate = nullptr;
		for (UINT Index = 0; Factory4->EnumAdapters1(Index, &Candidate) != DXGI_ERROR_NOT_FOUND; ++Index)
		{
			DXGI_ADAPTER_DESC1 CandDesc = {};
			if (SUCCEEDED(Candidate->GetDesc1(&CandDesc)) && ((CandDesc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) == 0))
			{
				if (SUCCEEDED(Candidate->QueryInterface(IID_PPV_ARGS(&Adapter3))) && Adapter3)
				{
					Desc = CandDesc;
					bFound = true;
					Candidate->Release();
					break;
				}
			}
			Candidate->Release();
			Candidate = nullptr;
		}
	}

	if (bFound && Adapter3)
	{
		OutDedicatedVramMB = int32(FMath::Min<uint64>(Desc.DedicatedVideoMemory / (1024ull * 1024ull), 1048576ull));
		OutAdapterName = FString(Desc.Description).TrimStartAndEnd();
		DXGI_QUERY_VIDEO_MEMORY_INFO MemInfo = {};
		if (SUCCEEDED(Adapter3->QueryVideoMemoryInfo(0, DXGI_MEMORY_SEGMENT_GROUP_LOCAL, &MemInfo)))
		{
			OutLocalBudgetMB = int32(FMath::Min<uint64>(MemInfo.Budget / (1024ull * 1024ull), 1048576ull));
		}
	}

	if (Adapter3) Adapter3->Release();
	Factory4->Release();
	return bFound && OutDedicatedVramMB > 0;
#else
	return false;
#endif
}

void ReapplyCurrentScalabilityCaps(bool bInShowroom, bool bDlssActive)
{
	if (GApplyingCaps)
	{
		return;
	}
	GApplyingCaps = true;
	GCurrentInShowroom = bInShowroom;
	GCurrentDlssActive = bDlssActive;

	const ETourVramTier ActiveTier = GProfileInitialized ? GActiveProfile.ResolvedTier : ETourVramTier::High16GBPlus;
	const FTourVramTierBudget Budget = GetBudgetForTier(ActiveTier);

	IConsoleManager& Console = IConsoleManager::Get();
	const IConsoleVariable* SgShadow = Console.FindConsoleVariable(TEXT("sg.ShadowQuality"));
	const IConsoleVariable* SgAA = Console.FindConsoleVariable(TEXT("sg.AntiAliasingQuality"));
	const IConsoleVariable* SgGI = Console.FindConsoleVariable(TEXT("sg.GlobalIlluminationQuality"));
	const IConsoleVariable* SgTex = Console.FindConsoleVariable(TEXT("sg.TextureQuality"));
	const IConsoleVariable* SgRefl = Console.FindConsoleVariable(TEXT("sg.ReflectionQuality"));
	const IConsoleVariable* SgPP = Console.FindConsoleVariable(TEXT("sg.PostProcessQuality"));

	const int32 ShadowLevel = SgShadow ? FMath::Clamp(SgShadow->GetInt(), 0, 4) : 3;
	const int32 AALevel = SgAA ? FMath::Clamp(SgAA->GetInt(), 0, 4) : 3;
	const int32 GILevel = SgGI ? FMath::Clamp(SgGI->GetInt(), 0, 4) : 3;
	const int32 TexLevel = SgTex ? FMath::Clamp(SgTex->GetInt(), 0, 4) : 3;
	const int32 ReflLevel = SgRefl ? FMath::Clamp(SgRefl->GetInt(), 0, 4) : 3;
	const int32 PPLevel = SgPP ? FMath::Clamp(SgPP->GetInt(), 0, 4) : 3;

	GLastSgShadow = ShadowLevel;
	GLastSgAA = AALevel;
	GLastSgGI = GILevel;
	GLastSgTex = TexLevel;
	GLastSgRefl = ReflLevel;
	GLastSgPP = PPLevel;

	const int32 DefaultVsmPages = (ShadowLevel >= 3) ? 4096 : (ShadowLevel == 2 ? 2048 : (ShadowLevel == 1 ? 1024 : 512));
	const int32 DefaultTsrHist = (AALevel >= 3) ? 150 : 100;
	const int32 DefaultAtlas = (GILevel >= 3) ? 4096 : (GILevel == 2 ? 3584 : 2048);
	const int32 DefaultStreamPool = (TexLevel >= 4) ? 3072 : (TexLevel == 3 ? 2048 : (TexLevel == 2 ? 1536 : 1024));
	const float DefaultMaxRough = (ReflLevel >= 4) ? 0.45f : (ReflLevel == 3 ? 0.36f : 0.20f);
	const int32 DefaultDofQual = (PPLevel >= 4) ? 4 : (PPLevel >= 2 ? 2 : 0);
	const int32 DefaultLightShaft = (PPLevel >= 3) ? 1 : 0;

	const int32 TierVsmPages = ReadScalabilityInt(TEXT("ShadowQuality"), ShadowLevel, TEXT("r.Shadow.Virtual.MaxPhysicalPages"), DefaultVsmPages);
	const int32 TierTsrHist = ReadScalabilityInt(TEXT("AntiAliasingQuality"), AALevel, TEXT("r.TSR.History.ScreenPercentage"), DefaultTsrHist);
	const int32 TierAtlas = ReadScalabilityInt(TEXT("GlobalIlluminationQuality"), GILevel, TEXT("r.LumenScene.SurfaceCache.AtlasSize"), DefaultAtlas);
	const int32 TierStreamPool = ReadScalabilityInt(TEXT("TextureQuality"), TexLevel, TEXT("r.Streaming.PoolSize"), DefaultStreamPool);
	const float TierMaxRough = ReadScalabilityFloat(TEXT("ReflectionQuality"), ReflLevel, TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp"), DefaultMaxRough);
	const int32 TierDofQual = ReadScalabilityInt(TEXT("PostProcessQuality"), PPLevel, TEXT("r.DepthOfFieldQuality"), DefaultDofQual);
	const int32 TierLightShaft = ReadScalabilityInt(TEXT("PostProcessQuality"), PPLevel, TEXT("r.LightShaftQuality"), DefaultLightShaft);

	const int32 EffVsmPages = ResolveEffectiveVsmPhysicalPages(TierVsmPages, ActiveTier, bInShowroom);
	const int32 EffTsrHist = ResolveEffectiveTsrHistoryScreenPercentage(TierTsrHist, ActiveTier, bInShowroom, bDlssActive);
	const int32 EffAtlas = ResolveEffectiveLumenSurfaceCacheAtlasSize(TierAtlas, ActiveTier);
	const int32 EffStreamPool = ResolveEffectiveStreamingPoolSizeMB(TierStreamPool, ActiveTier);
	const float EffMaxRough = ResolveEffectiveLumenReflectionMaxRoughness(TierMaxRough, ActiveTier, bInShowroom);
	const int32 EffDofQual = ResolveEffectiveDepthOfFieldQuality(TierDofQual, ActiveTier);
	const int32 EffLightShaft = ResolveEffectiveLightShaftQuality(TierLightShaft, ActiveTier);
	const int32 EffVrtMode = ResolveEffectiveVolumetricRenderTargetMode(VolumetricRenderTargetModeReconstructHalfRes, ActiveTier);

	if (IConsoleVariable* Var = Console.FindConsoleVariable(TEXT("r.Shadow.Virtual.MaxPhysicalPages")))
	{
		if (CanModifyScalabilityCvar(Var) && Var->GetInt() != EffVsmPages)
		{
			Var->Set(EffVsmPages, ECVF_SetByScalability);
		}
	}
	if (IConsoleVariable* Var = Console.FindConsoleVariable(TEXT("r.TSR.History.ScreenPercentage")))
	{
		if (CanModifyScalabilityCvar(Var) && Var->GetInt() != EffTsrHist)
		{
			Var->Set(EffTsrHist, ECVF_SetByScalability);
		}
	}
	if (IConsoleVariable* Var = Console.FindConsoleVariable(TEXT("r.LumenScene.SurfaceCache.AtlasSize")))
	{
		if (CanModifyScalabilityCvar(Var) && Var->GetInt() != EffAtlas)
		{
			Var->Set(EffAtlas, ECVF_SetByScalability);
		}
	}
	if (IConsoleVariable* Var = Console.FindConsoleVariable(TEXT("r.Streaming.PoolSize")))
	{
		if (CanModifyCodeCvar(Var) && Var->GetInt() != EffStreamPool)
		{
			Var->Set(EffStreamPool, ECVF_SetByCode);
		}
	}
	if (IConsoleVariable* Var = Console.FindConsoleVariable(TEXT("r.Streaming.MaxTempMemoryAllowed")))
	{
		if (CanModifyCodeCvar(Var) && Var->GetInt() != Budget.MaxStreamingTempMemoryMB)
		{
			Var->Set(Budget.MaxStreamingTempMemoryMB, ECVF_SetByCode);
		}
	}
	if (IConsoleVariable* Var = Console.FindConsoleVariable(TEXT("r.RenderTargetPoolMin")))
	{
		if (CanModifyCodeCvar(Var) && Var->GetInt() != Budget.RenderTargetPoolMinMB)
		{
			Var->Set(Budget.RenderTargetPoolMinMB, ECVF_SetByCode);
		}
	}
	// Wave 2.2C (C3): Bound UE 5.9 Nanite streaming pool (512 MB default -> 256 MB on <=8 GB tier,
	// reclaiming ~256 MB dedicated VRAM + staging pages with zero visual loss).
	if (IConsoleVariable* Var = Console.FindConsoleVariable(TEXT("r.Nanite.Streaming.StreamingPoolSize")))
	{
		const int32 EffNanitePool = ResolveEffectiveNaniteStreamingPoolSizeMB(512, ActiveTier);
		if (CanModifyCodeCvar(Var) && Var->GetInt() != EffNanitePool)
		{
			Var->Set(EffNanitePool, ECVF_SetByCode);
		}
	}
	if (IConsoleVariable* Var = Console.FindConsoleVariable(TEXT("r.Nanite.Streaming.MaxPendingPages")))
	{
		if (CanModifyCodeCvar(Var) && Var->GetInt() != Budget.MaxNanitePendingPages)
		{
			Var->Set(Budget.MaxNanitePendingPages, ECVF_SetByCode);
		}
	}
	if (IConsoleVariable* Var = Console.FindConsoleVariable(TEXT("r.Streaming.LimitPoolSizeToVRAM")))
	{
		const int32 WantLimit = (ActiveTier == ETourVramTier::Constrained8GB) ? 1 : 0;
		if (CanModifyCodeCvar(Var) && Var->GetInt() != WantLimit)
		{
			Var->Set(WantLimit, ECVF_SetByCode);
		}
	}
	// Visuals 3.0 Wave 3 + Perf 2.3 Wave 2.3A (Pillars A1 & A3):
	// Cap Lumen reflections roughness clamp (0.30 on <=8 GB), TV CircleDOF (0 on <=8 GB),
	// LightShaftQuality (0 on <=8 GB), MotionBlur (Quality<=2, HalfResGather=1), and
	// r.AnisotropicMaterials (0 on <=8 GB) so Chase & TV HeavyRain stay <= 1450 MB RT Pool.
	if (IConsoleVariable* RoughVar = Console.FindConsoleVariable(TEXT("r.Lumen.Reflections.MaxRoughnessToTraceClamp")))
	{
		if (CanModifyScalabilityCvar(RoughVar) && !FMath::IsNearlyEqual(RoughVar->GetFloat(), EffMaxRough, 1.e-4f))
		{
			RoughVar->Set(EffMaxRough, ECVF_SetByScalability);
		}
	}
	if (IConsoleVariable* DofVar = Console.FindConsoleVariable(TEXT("r.DepthOfFieldQuality")))
	{
		if (CanModifyScalabilityCvar(DofVar) && DofVar->GetInt() != EffDofQual)
		{
			DofVar->Set(EffDofQual, ECVF_SetByScalability);
		}
	}
	if (IConsoleVariable* ShaftVar = Console.FindConsoleVariable(TEXT("r.LightShaftQuality")))
	{
		if (CanModifyScalabilityCvar(ShaftVar) && ShaftVar->GetInt() != EffLightShaft)
		{
			ShaftVar->Set(EffLightShaft, ECVF_SetByScalability);
		}
	}
	if (IConsoleVariable* VrtModeVar = Console.FindConsoleVariable(TEXT("r.VolumetricRenderTarget.Mode")))
	{
		if (CanModifyScalabilityCvar(VrtModeVar) && VrtModeVar->GetInt() != EffVrtMode)
		{
			VrtModeVar->Set(EffVrtMode, ECVF_SetByScalability);
		}
	}
	if (!Budget.bAllowAnisotropicMaterials)
	{
		if (IConsoleVariable* AnisoVar = Console.FindConsoleVariable(TEXT("r.AnisotropicMaterials")))
		{
			if (CanModifyCodeCvar(AnisoVar) && AnisoVar->GetInt() != 0)
			{
				AnisoVar->Set(0, ECVF_SetByCode);
			}
		}
	}
	if (ActiveTier == ETourVramTier::Constrained8GB)
	{
		if (IConsoleVariable* MbQual = Console.FindConsoleVariable(TEXT("r.MotionBlurQuality")))
		{
			if (CanModifyScalabilityCvar(MbQual) && MbQual->GetInt() > 2)
			{
				MbQual->Set(2, ECVF_SetByScalability);
			}
		}
		if (IConsoleVariable* MbHalf = Console.FindConsoleVariable(TEXT("r.MotionBlur.HalfResGather")))
		{
			if (CanModifyScalabilityCvar(MbHalf) && MbHalf->GetInt() != 1)
			{
				MbHalf->Set(1, ECVF_SetByScalability);
			}
		}
	}

	GApplyingCaps = false;
}

FTourVramProbeResult RefreshAndApplyActiveBudget(bool bInShowroom, bool bDlssActive, bool bLogSummary)
{
	EnsureSinkRegistered();

	int32 HwVramMB = 0;
	int32 HwBudgetMB = 0;
	FString AdapterName;
	if (!GTestOverrideEnabled)
	{
		QueryHardwareDedicatedVram(HwVramMB, HwBudgetMB, AdapterName);
	}

	const int32 OvMB = CVarTourVramOverrideMB.GetValueOnGameThread();
	const FString OvTier = CVarTourVramTier.GetValueOnGameThread();
	GLastOverrideMB = OvMB;
	GLastOverrideTier = OvTier;

	if (GTestOverrideEnabled)
	{
		GActiveProfile = FTourVramProbeResult{};
		GActiveProfile.ResolvedTier = GTestOverrideTier;
		GActiveProfile.EffectiveVramMB = GTestOverrideMB > 0
			? GTestOverrideMB
			: (GTestOverrideTier == ETourVramTier::Constrained8GB ? 8192
				: (GTestOverrideTier == ETourVramTier::Standard12GB ? 12288 : 16384));
		GActiveProfile.bOverrideActive = true;
		GActiveProfile.OverrideSource = TEXT("UnitTest");
	}
	else
	{
		GActiveProfile = ResolveVramProfile(
			FCommandLine::Get(), HwVramMB, HwBudgetMB, AdapterName, OvMB, OvTier);
	}
	GProfileInitialized = true;

	ReapplyCurrentScalabilityCaps(bInShowroom, bDlssActive);

	if (bLogSummary)
	{
		const FTourVramTierBudget B = GetBudgetForTier(GActiveProfile.ResolvedTier);
		UE_LOG(LogTemp, Display,
			TEXT("TOUR vram tier=%s detectedMB=%d effectiveMB=%d localBudgetMB=%d override=%s adapter=\"%s\" showroom=%d dlss=%d caps(vsm=%d tsrHist=%d atlas=%d stream=%d rtPoolMin=%d nanitePool=%d groundMask=%d vrtMode=%d reflRough=%.2f)"),
			VramTierName(GActiveProfile.ResolvedTier),
			GActiveProfile.DetectedDedicatedVramMB,
			GActiveProfile.EffectiveVramMB,
			GActiveProfile.DetectedLocalBudgetMB,
			GActiveProfile.bOverrideActive ? *GActiveProfile.OverrideSource : TEXT("none"),
			GActiveProfile.AdapterName.IsEmpty() ? TEXT("NullRHI/Unknown") : *GActiveProfile.AdapterName,
			bInShowroom ? 1 : 0,
			bDlssActive ? 1 : 0,
			ResolveEffectiveVsmPhysicalPages(B.MaxVsmPhysicalPages, GActiveProfile.ResolvedTier, bInShowroom),
			ResolveEffectiveTsrHistoryScreenPercentage(B.MaxTsrHistoryScreenPercentage, GActiveProfile.ResolvedTier, bInShowroom, bDlssActive),
			B.MaxLumenSurfaceCacheAtlasSize,
			B.MaxStreamingPoolSizeMB,
			B.RenderTargetPoolMinMB,
			B.MaxNaniteStreamingPoolSizeMB,
			B.GroundMaskMaxResolution,
			ResolveEffectiveVolumetricRenderTargetMode(VolumetricRenderTargetModeReconstructHalfRes, GActiveProfile.ResolvedTier),
			B.MaxLumenReflectionsRoughnessClamp);
	}

	return GActiveProfile;
}

FTourVramProbeResult GetActiveProfile()
{
	// Perf 2.3 Wave 2.3A (Pillar 2.3-A3): Lazily resolve profile on first query (e.g. when
	// ATourTrack spawns GroundMaskTexture before ATourDriver::BeginPlay calls RefreshAndApplyActiveBudget)
	// so Constrained8GB reliably downscales GroundMaskTexture 2048 -> 1024 (-12 MB NonStreaming VRAM).
	if (!GProfileInitialized && !GTestOverrideEnabled)
	{
		int32 HwVramMB = 0;
		int32 HwBudgetMB = 0;
		FString AdapterName;
		QueryHardwareDedicatedVram(HwVramMB, HwBudgetMB, AdapterName);
		const int32 OvMB = CVarTourVramOverrideMB.GetValueOnAnyThread();
		const FString OvTier = CVarTourVramTier.GetValueOnAnyThread();
		GActiveProfile = ResolveVramProfile(
			FCommandLine::Get(), HwVramMB, HwBudgetMB, AdapterName, OvMB, OvTier);
		GProfileInitialized = true;
	}
	return GActiveProfile;
}

void SetTestOverride(bool bEnable, ETourVramTier ForcedTier, int32 SimulatedMB)
{
	GTestOverrideEnabled = bEnable;
	GTestOverrideTier = ForcedTier;
	GTestOverrideMB = SimulatedMB;
	if (!bEnable)
	{
		GProfileInitialized = false;
		GActiveProfile = FTourVramProbeResult{};
	}
}
} // namespace TourVramBudget
