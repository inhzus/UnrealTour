#pragma once

#include "CoreMinimal.h"

namespace TourVramBudget
{
	enum class ETourVramTier : uint8
	{
		Constrained8GB = 0, // <= 8.5 GiB dedicated VRAM (6-8 GB class GPUs)
		Standard12GB   = 1, // > 8.5 GiB and < 14 GiB dedicated VRAM (10-12 GB class GPUs)
		High16GBPlus   = 2  // >= 14 GiB dedicated VRAM (16 GB+ class GPUs, full-fidelity defaults)
	};

	struct FTourVramTierBudget
	{
		ETourVramTier Tier = ETourVramTier::High16GBPlus;
		int32 MaxTsrHistoryScreenPercentage = 150;
		int32 MaxVsmPhysicalPages = 4096;
		int32 MaxLumenSurfaceCacheAtlasSize = 4096;
		int32 MaxStreamingPoolSizeMB = 2048;
		int32 MaxStreamingTempMemoryMB = 16;
		int32 RenderTargetPoolMinMB = 1000;
		int32 TargetRenderTargetPoolPeakMB = 2100;
		// Wave 2.2C (C3): 8 GB VRAM headroom hardening caps (Nanite streaming pool + GroundMask resolution).
		int32 MaxNaniteStreamingPoolSizeMB = 512;
		int32 MaxNanitePendingPages = 128;
		int32 GroundMaskMaxResolution = 2048;
		// Perf 2.3 Wave 2.3A (Pillars A1 & A3) + Perf 2.4 (Item 621): 8 GB RT Pool & HeavyRain Lumen/PostProcess caps.
		float MaxLumenReflectionsRoughnessClamp = 0.45f;
		int32 MaxDepthOfFieldQuality = 4;
		int32 MaxLightShaftQuality = 1;
		bool bAllowAnisotropicMaterials = true;
		// Perf 2.4 (Item 621): r.VolumetricRenderTarget.Mode (0 = half-res temporal reconstruct,
		// 1 = direct half-res trace skipping 6x reconstruct/secondary RTs -> -90.0 MB 4K RT Pool on <=8 GB).
		int32 VolumetricRenderTargetMode = 0;
	};

	struct FTourVramProbeResult
	{
		int32 DetectedDedicatedVramMB = 0; // Hardware DXGI dedicated VRAM (0 if NullRHI / unavailable)
		int32 DetectedLocalBudgetMB = 0;   // DXGI QueryVideoMemoryInfo Local Budget (informational)
		int32 EffectiveVramMB = 0;         // After deterministic override if active
		ETourVramTier ResolvedTier = ETourVramTier::High16GBPlus;
		bool bDetectedHardware = false;
		bool bOverrideActive = false;
		FString AdapterName;
		FString OverrideSource;
	};

	// Thresholds in MiB (8.5 GiB upper bound safely classifies 8 GB cards reporting 7950-8192 MiB).
	inline constexpr int32 Constrained8GBMaxMB = 8704;
	inline constexpr int32 Standard12GBMaxMB   = 14335;

	// Showroom-scoped RenderTargetPool reclamation caps (Showroom hides the 5.8 km track and
	// renders 1 hero car + 1 studio gallery + 1 shadowed key light, with zero distant rivals).
	// Preserves FrontLayer translucency glass reflections 100% intact while reclaiming > 400 MB RT pool.
	inline constexpr int32 ShowroomVsmMaxPhysicalPages = 2048;
	inline constexpr int32 ShowroomTsrHistoryScreenPercentage = 100;

	// Perf 2.4 (Item 621): Named 8 GB VRAM tier constants (physical/engineering rationale):
	// - VolumetricRenderTargetModeDirectHalfRes (1): skips 6x half-res temporal reconstruction & MinMaxDepth
	//   buffers on <=8 GB GPUs (-90.0 MB 4K RT Pool across Chase Rain, TV Rain, Clear, and Showroom).
	// - Constrained8GBMaxReflectionRoughness (0.30f): retained after empirical HeavyRain ablation showed
	//   0.28f saved -0.96..-1.13 ms GPU but dropped combined 8 GB Rain 4K SSIM to 0.99096 (< 0.992 gate).
	inline constexpr int32 VolumetricRenderTargetModeReconstructHalfRes = 0;
	inline constexpr int32 VolumetricRenderTargetModeDirectHalfRes      = 1;
	inline constexpr float Constrained8GBMaxReflectionRoughness         = 0.30f;

	// Pure, deterministic classification and budget lookup helpers (unit-testable without RHI).
	UNREALTOUR_API ETourVramTier ClassifyDedicatedVramMB(int32 DedicatedVramMB);
	UNREALTOUR_API bool TryParseVramTier(const FString& Text, ETourVramTier& OutTier);
	UNREALTOUR_API const TCHAR* VramTierName(ETourVramTier Tier);
	UNREALTOUR_API FTourVramTierBudget GetBudgetForTier(ETourVramTier Tier);

	// Parses deterministic test/CLI overrides:
	//   -TourVramTier=8gb|12gb|16gb|auto (aliases: low|medium|high|constrained|standard|full)
	//   -TourVramBudgetMB=<int> (e.g. 8192 simulates an 8 GB GPU)
	UNREALTOUR_API FTourVramProbeResult ResolveVramProfile(
		const TCHAR* CommandLine,
		int32 DetectedDedicatedVramMB,
		int32 DetectedLocalBudgetMB = 0,
		const FString& AdapterName = FString(),
		int32 CVarOverrideMB = 0,
		const FString& CVarOverrideTier = FString());

	// Computes effective upper-bound CVar values combining scalability tier, VRAM tier, Showroom
	// state, and active DLSS state (strictly upper-bounded: never upgrades Low/Medium presets).
	UNREALTOUR_API int32 ResolveEffectiveVsmPhysicalPages(
		int32 ScalabilityPages, ETourVramTier Tier, bool bInShowroom);
	UNREALTOUR_API int32 ResolveEffectiveTsrHistoryScreenPercentage(
		int32 ScalabilityHistoryPct, ETourVramTier Tier, bool bInShowroom, bool bDlssActive);
	UNREALTOUR_API int32 ResolveEffectiveLumenSurfaceCacheAtlasSize(
		int32 ScalabilityAtlasSize, ETourVramTier Tier);
	UNREALTOUR_API int32 ResolveEffectiveStreamingPoolSizeMB(
		int32 ScalabilityPoolMB, ETourVramTier Tier);
	UNREALTOUR_API int32 ResolveEffectiveNaniteStreamingPoolSizeMB(
		int32 BasePoolMB, ETourVramTier Tier);
	UNREALTOUR_API int32 ResolveGroundMaskMaxResolution(ETourVramTier Tier);
	UNREALTOUR_API float ResolveEffectiveLumenReflectionMaxRoughness(
		float ScalabilityClamp, ETourVramTier Tier, bool bInShowroom);
	UNREALTOUR_API int32 ResolveEffectiveDepthOfFieldQuality(
		int32 ScalabilityQuality, ETourVramTier Tier);
	UNREALTOUR_API int32 ResolveEffectiveLightShaftQuality(
		int32 ScalabilityQuality, ETourVramTier Tier);
	UNREALTOUR_API int32 ResolveEffectiveVolumetricRenderTargetMode(
		int32 BaseMode, ETourVramTier Tier);
	UNREALTOUR_API bool DoesTierAllowAnisotropicMaterials(ETourVramTier Tier);
	UNREALTOUR_API bool DoesActiveTierAllowAnisotropicMaterials();
	UNREALTOUR_API bool DoesActiveTierAllowTelephotoDof();

	// Queries DXGI hardware dedicated VRAM on Win64 (safe no-op in NullRHI / non-Windows).
	UNREALTOUR_API bool QueryHardwareDedicatedVram(
		int32& OutDedicatedVramMB, int32& OutLocalBudgetMB, FString& OutAdapterName);

	// Initializes (or refreshes) the active VRAM profile, installs the scalability CVar sink
	// once, and applies all RenderTargetPool / VSM / Lumen / TSR / Streaming upper-bound caps.
	UNREALTOUR_API FTourVramProbeResult RefreshAndApplyActiveBudget(
		bool bInShowroom, bool bDlssActive, bool bLogSummary = false);

	// Re-applies active VRAM tier + Showroom + DLSS caps against current sg.* scalability levels.
	UNREALTOUR_API void ReapplyCurrentScalabilityCaps(bool bInShowroom, bool bDlssActive);

	// Returns the last resolved VRAM profile and current runtime flags.
	UNREALTOUR_API FTourVramProbeResult GetActiveProfile();

	// Deterministic test override hook (restores auto detection when OverrideMB <= 0 and !bForceTier).
	UNREALTOUR_API void SetTestOverride(bool bEnable, ETourVramTier ForcedTier = ETourVramTier::High16GBPlus, int32 SimulatedMB = 0);
}
