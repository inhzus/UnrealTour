#pragma once

#include "CoreMinimal.h"
#include "../TourAtmosphereTypes.h"
#include "../TourSettings.h"
#include "../Vehicle/TourVehicleTypes.h"

/**
 * TourCameraOptics — Visuals 3.0 Wave 3 & Wave 4 Physical Camera Optics,
 * Rotational Wheel-Blur, Canopy Light-Shaft, Volumetric Spray Scattering,
 * and Race-Stint Micro-Detail Constants & Pure Solvers.
 *
 * Every parameter is physically grounded (shutter speed in seconds, focal length
 * in mm on a 36 mm full-frame sensor, f-stop aperture, angular velocity in rad/s,
 * solar elevation in degrees, Henyey-Greenstein scattering asymmetry g, Beer-Lambert
 * extinction in cm^-1) with zero ad-hoc magic numbers.
 */
namespace TourCameraOptics
{
	// =========================================================================
	// 1. Physical Shutter Motion Blur Constants (60 Hz target basis)
	// =========================================================================
	inline constexpr float MotionBlurTargetFps             = 60.0f;         // Hz, reference shutter frame-rate anchor
	inline constexpr float ChaseCloseShutterSpeedSec       = 1.0f / 120.0f; // s, 180 deg crisp gameplay shutter (0.50 @ 60 Hz)
	inline constexpr float ChaseFarShutterSpeedSec         = 1.0f / 135.0f; // s, slightly tighter wide-chase shutter
	inline constexpr float HoodShutterSpeedSec             = 1.0f / 200.0f; // s, restrained hood shutter (apex/markers razor sharp)
	inline constexpr float RoofShutterSpeedSec             = 1.0f / 175.0f; // s, FIA roof-pod T-Cam crisp shutter
	inline constexpr float OnboardShutterSpeedSec          = 1.0f / 180.0f; // s, roll-cage onboard crisp shutter
	inline constexpr float BumperShutterSpeedSec           = 1.0f / 160.0f; // s, low bumper speed-sensation shutter
	inline constexpr float TvApexPanShutterSpeedSec        = 1.0f / 65.0f;  // s, broadcast ~1/60 s panning sensation
	inline constexpr float TvLowKerbShutterSpeedSec        = 1.0f / 60.0f;  // s, kerbside high-speed panning streak
	inline constexpr float TvFrontApproachShutterSpeedSec  = 1.0f / 100.0f; // s, telephoto approach shutter
	inline constexpr float TvRearRecedingShutterSpeedSec   = 1.0f / 90.0f;  // s, exit acceleration sweep shutter
	inline constexpr float TvElevatedSweepShutterSpeedSec  = 1.0f / 115.0f; // s, crane/helicopter geographic anchor

	inline constexpr float ChaseCloseMaxBlurPct            = 2.4f;          // % viewport width cap (keeps car locked, blurs tarmac)
	inline constexpr float ChaseFarMaxBlurPct              = 2.1f;          // % viewport width cap
	inline constexpr float HoodMaxBlurPct                  = 1.5f;          // % viewport width cap
	inline constexpr float RoofMaxBlurPct                  = 1.6f;          // % viewport width cap
	inline constexpr float OnboardMaxBlurPct               = 1.5f;          // % viewport width cap
	inline constexpr float BumperMaxBlurPct                = 2.0f;          // % viewport width cap
	inline constexpr float TvApexPanMaxBlurPct             = 3.8f;          // % viewport width cap (panning background streaks)
	inline constexpr float TvLowKerbMaxBlurPct             = 4.2f;          // % viewport width cap
	inline constexpr float TvFrontApproachMaxBlurPct       = 2.8f;          // % viewport width cap
	inline constexpr float TvRearRecedingMaxBlurPct        = 3.1f;          // % viewport width cap
	inline constexpr float TvElevatedSweepMaxBlurPct       = 2.4f;          // % viewport width cap
	inline constexpr float DefaultPerObjectBlurSize        = 0.5f;          // UE default per-object velocity threshold
	inline constexpr float MinMotionBlurSpeedMps           = 1.0f;          // m/s, below this stationary speed blur = 0
	// Visuals 3.1A: DLSS-G Frame Generation shutter scaling (shortens exposure so optical-flow
	// synthesized intermediate frames avoid double-blurring high-speed trackside features, +0.00 ms).
	inline constexpr float FrameGen2xShutterScale          = 0.65f;         // 2x DLSS-G Frame Generation
	inline constexpr float FrameGen3x4xShutterScale        = 0.50f;         // 3x / 4x Multi-Frame Generation

	// =========================================================================
	// 2. Full-Frame 35 mm Telephoto Optics & Conservative Broadcast DoF
	// =========================================================================
	inline constexpr float FullFrameSensorWidthMm          = 36.0f;         // mm, 35 mm cinema/broadcast sensor width
	inline constexpr float TelephotoDofMaxHfovDeg          = 40.0f;         // deg, DoF fades off above 40 deg HFOV (~50 mm)
	inline constexpr float TelephotoDofFullHfovDeg         = 26.0f;         // deg, peak telephoto compression (~78 mm)
	inline constexpr float TelephotoDofMinDistCm           = 600.0f;        // cm (6 m), disable DoF inside ultra-close clipping range
	inline constexpr float TelephotoDofCloseGuardDistCm    = 1600.0f;       // cm (16 m), stop down at close range to keep pack sharp
	inline constexpr float TelephotoMinFstop               = 6.3f;          // f/6.3 peak telephoto (wide DOF keeps 2-car battle sharp)
	inline constexpr float TelephotoCloseMinFstop          = 8.5f;          // f/8.5 floor when car is closer than 16 m
	inline constexpr float TelephotoMaxFstop               = 16.0f;         // f/16.0 wide end before disabling DoF
	inline constexpr float DefaultChaseVignette            = 0.12f;         // subtle photographic framing vignette
	inline constexpr float TvTelephotoVignette             = 0.16f;         // subtle broadcast long-lens optical falloff
	inline constexpr float TvTelephotoBloomMultiplier      = 1.10f;         // subtle telephoto highlight halation boost

	// =========================================================================
	// 3. Morning / Dusk Canopy God-Rays / Light Shafts (Solar-Elevation Gated)
	// =========================================================================
	inline constexpr float LightShaftMinSolarElevDeg       = 3.0f;          // deg, horizon extinction floor
	inline constexpr float LightShaftMaxSolarElevDeg       = 22.0f;         // deg, active Morning/Dusk, strictly OFF at Noon (>=48 deg)
	inline constexpr float LightShaftPeakSolarElevDeg      = 12.0f;         // deg, peak low-angle canopy shaft contrast
	inline constexpr float LightShaftClearOcclusionDark    = 0.28f;         // restrained occlusion darkness (zero black crush)
	inline constexpr float LightShaftCloudyOcclusionDark   = 0.20f;         // gentler occlusion under broken clouds
	inline constexpr float LightShaftOcclusionDepthCm      = 65000.0f;      // cm (650 m), covers Monza/Spa/Suzuka tree corridors
	inline constexpr float LightShaftClearBloomScale       = 0.032f;        // ultra-restrained bloom (zero Dusk whiteout)
	inline constexpr float LightShaftClearBloomThreshold   = 4.2f;          // high HDR threshold (sun disc / canopy gaps only)
	inline constexpr float LightShaftClearBloomMaxBright   = 2.4f;          // hard HDR ceiling preventing milky veil

	// =========================================================================
	// 4. Rotating Wheel-Blur Disc & Angular Velocity Blend
	// =========================================================================
	inline constexpr float WheelBlurOnsetOmegaRadS         = 22.0f;         // rad/s (~26 km/h @ 0.33 m radius): radial blur onset
	inline constexpr float WheelBlurFullOmegaRadS          = 95.0f;         // rad/s (~113 km/h): full anisotropic rim blur
	inline constexpr float WheelBlurMaxDiscOpacity         = 0.86f;         // keeps stationary caliper & glowing rotor legible behind spokes
	inline constexpr float WheelBlurSpinClampStartOmega    = 24.0f;         // rad/s: begin damping opaque wheel per-frame angle step
	inline constexpr float WheelBlurMaxVisualStepDeg       = 3.5f;          // deg/frame cap at full blur (eliminates linear spoke smear!)
	inline constexpr float WheelBlurFullMotionNormRadS     = 80.0f;         // rad/s normalization scale for SpinSpeed MID param
	inline constexpr const TCHAR* WheelRadialBlurMatPath   = TEXT("/Game/Vehicle/M_WheelRadialBlur.M_WheelRadialBlur");

	// Visuals 3.1B: Per-car forged wheel radial-blur profile (spoke count, rim finish tint, lip sheen & spoke density).
	struct FWheelBlurProfile
	{
		FLinearColor RimTint  = FLinearColor(0.14f, 0.15f, 0.17f, 1.0f);
		float SpokeCount      = 10.0f; // Physical forged spoke cadence driving radial blur harmonics
		float RimLipHighlight = 0.28f; // Machined outer rim lip brightness boost
		float SpokeDensity    = 0.44f; // Mid-spoke disc opacity weight preserving stationary caliper/rotor legibility
	};

	inline FWheelBlurProfile ResolveWheelBlurProfile(ETourVehicleId VehicleId)
	{
		switch (VehicleId)
		{
		case ETourVehicleId::HuracanGt3:
			// 10-spoke center-lock satin anthracite forged race rim
			return { FLinearColor(0.105f, 0.112f, 0.126f, 1.0f), 10.0f, 0.25f, 0.45f };
		case ETourVehicleId::Porsche992Gt3R:
			// 5-Y (10-spoke) BBS satin dark titanium-bronze forged rim
			return { FLinearColor(0.155f, 0.145f, 0.128f, 1.0f), 10.0f, 0.30f, 0.43f };
		case ETourVehicleId::MercedesAmgGt3Evo:
			// 6-twin (12-spoke) machined forged silver-anthracite AMG race rim
			return { FLinearColor(0.240f, 0.250f, 0.268f, 1.0f), 12.0f, 0.36f, 0.47f };
		case ETourVehicleId::BmwM4Gt3:
			// 5-Y (10-spoke) motorsport satin black forged M4 GT3 rim
			return { FLinearColor(0.068f, 0.072f, 0.082f, 1.0f), 10.0f, 0.22f, 0.42f };
		case ETourVehicleId::McLaren720SGt3:
			// 10-spoke lightweight matte graphite McLaren motorsport rim
			return { FLinearColor(0.122f, 0.130f, 0.145f, 1.0f), 10.0f, 0.27f, 0.44f };
		case ETourVehicleId::Su7Ultra:
		default:
			// 5-double (10-spoke) machined diamond-cut gunmetal SU7 Ultra forged rim
			return { FLinearColor(0.185f, 0.195f, 0.215f, 1.0f), 10.0f, 0.42f, 0.48f };
		}
	}

	// =========================================================================
	// 5. Wave 4 Volumetric Spray Headlight Scattering & Race-Stint Micro-Details
	// =========================================================================
	inline constexpr float WetSprayForwardScatterG         = 0.72f;         // Henyey-Greenstein asymmetry g for water droplets
	inline constexpr float TireSmokeForwardScatterG        = 0.65f;         // Henyey-Greenstein asymmetry g for rubber/dust aerosols
	inline constexpr float HeadlightSprayExtinctionPerCm   = 0.00052f;      // cm^-1 Beer-Lambert attenuation along headlamp beam
	inline constexpr float HeadlightBeamRangeCm            = 5200.0f;       // cm (52 m), matches FocusHeadlightWetRadiusCm
	inline constexpr float HeadlightScatterDuskDryScale    = 0.42f;         // subtle dry-dusk smoke/dust forward scatter
	inline constexpr float HeadlightScatterRainPeakScale   = 1.00f;         // full wet-race headlight cone scatter in spray

	inline constexpr float BrakeDiscRimBounceMinTempC      = 380.0f;        // degC, matches BrakeDiscGlowStartTempC
	inline constexpr float BrakeDiscRimBounceSpanTempC     = 470.0f;        // degC, 380..850 C
	inline constexpr float BrakeDiscRimBouncePeakIntensity = 0.72f;         // analytic inner-rim/spoke metallic bounce ceiling

	inline constexpr float StintGrimeAccumPerKmDry         = 0.018f;        // grime/km on dry tarmac (~36 km to reach cap)
	inline constexpr float StintGrimeAccumPerKmWet         = 0.055f;        // grime/km in wet spray (~12 km to reach cap)
	inline constexpr float StintGrimeMaxLevel              = 0.65f;         // bounded lower-sill stint patina (0 in Showroom)
	inline constexpr float BrakeDustAccumPerHotBrakeSec    = 0.014f;        // rim brake-dust accumulation rate at peak rotor temp
	inline constexpr float BrakeDustMaxLevel               = 0.55f;         // bounded dark carbon dust on wheel rims (0 in Showroom)
	inline constexpr float StintWearDirtyEps               = 0.005f;        // dirty-check epsilon skipping redundant MID writes

	// =========================================================================
	// 6. Camera Optical Profile Types & Pure Solvers
	// =========================================================================
	enum class ECameraOpticalMode : uint8
	{
		Showroom        = 0,
		CircuitShowcase = 1,
		FrozenCapture   = 2,
		ChaseClose      = 3,
		ChaseFar        = 4,
		Hood            = 5,
		TvFrontApproach = 6,
		TvApexPan       = 7,
		TvRearReceding  = 8,
		TvElevatedSweep = 9,
		TvLowKerb       = 10,
		Roof            = 11,
		Onboard         = 12,
		Bumper          = 13
	};

	struct FCameraOpticalProfile
	{
		ECameraOpticalMode Mode        = ECameraOpticalMode::ChaseClose;
		float ShutterSpeedSec          = 0.0f;   // s (0 = motion blur disabled)
		float MotionBlurAmount         = 0.0f;   // [0..1] derived physically from ShutterSpeedSec * MotionBlurTargetFps
		float MotionBlurMaxPct         = 0.0f;   // % of viewport width
		float MotionBlurTargetFpsVal   = MotionBlurTargetFps;
		float MotionBlurPerObjSize     = DefaultPerObjectBlurSize;

		bool  bEnableTelephotoDof      = false;
		float FocalLengthMm            = 35.0f;  // mm on 36 mm full-frame sensor
		float FocalDistanceCm          = 0.0f;   // cm to focus car (0 = DOF off)
		float ApertureFstop            = TelephotoMaxFstop;
		float SensorWidthMm            = FullFrameSensorWidthMm;

		float VignetteIntensity        = DefaultChaseVignette;
		float BloomIntensityScale      = 1.0f;
	};

	struct FLightShaftProfile
	{
		bool  bEnableOcclusion         = false;
		bool  bEnableBloom             = false;
		float OcclusionMaskDarkness    = 0.08f;
		float OcclusionDepthRangeCm    = LightShaftOcclusionDepthCm;
		float BloomScale               = 0.012f;
		float BloomThreshold           = 5.0f;
		float BloomMaxBrightness       = 2.4f;
	};

	// Physical 35 mm full-frame equivalent focal length from horizontal FOV (degrees).
	inline float ComputeFocalLengthMmFromHfov(float HorizontalFovDeg)
	{
		const float SafeFov = FMath::Clamp(HorizontalFovDeg, 12.0f, 120.0f);
		const float HalfRad = FMath::DegreesToRadians(SafeFov * 0.5f);
		return FullFrameSensorWidthMm / FMath::Max(2.0f * FMath::Tan(HalfRad), 1.e-4f);
	}

	// Physical shutter exposure fraction at target frame rate (UE MotionBlurAmount).
	inline float ComputeMotionBlurAmountFromShutter(float ShutterSpeedSec, float TargetFps = MotionBlurTargetFps)
	{
		if (!FMath::IsFinite(ShutterSpeedSec) || ShutterSpeedSec <= 0.0f || TargetFps <= 0.0f)
		{
			return 0.0f;
		}
		return FMath::Clamp(ShutterSpeedSec * TargetFps, 0.0f, 1.0f);
	}

	// Visuals 3.1A: Pure DLSS-G Frame Generation shutter multiplier (1.0x off, 0.65x @ 2x, 0.50x @ 3x/4x).
	inline constexpr float ComputeFrameGenShutterScale(int32 FrameGenMultiplier)
	{
		if (FrameGenMultiplier >= 3)
		{
			return FrameGen3x4xShutterScale;
		}
		if (FrameGenMultiplier == 2)
		{
			return FrameGen2xShutterScale;
		}
		return 1.0f;
	}

	// Smooth physical angular-velocity wheel-blur blend [0..1] across [22..95] rad/s.
	inline float ComputeWheelBlurAlpha(float AbsOmegaRadS)
	{
		if (!FMath::IsFinite(AbsOmegaRadS) || AbsOmegaRadS <= WheelBlurOnsetOmegaRadS)
		{
			return 0.0f;
		}
		return FMath::SmoothStep(WheelBlurOnsetOmegaRadS, WheelBlurFullOmegaRadS, AbsOmegaRadS);
	}

	// Computes the safe visual per-frame spin step (deg) for the opaque rotating wheel mesh:
	// preserves exact 1:1 kinematic rotation below 24 rad/s and smoothly caps angular chord
	// velocity at racing speeds so UE linear motion blur never smears spokes across calipers.
	inline float ComputeAntiSmearWheelSpinStepDeg(float RawDeltaDeg, float AbsOmegaRadS, bool bAllowBlur)
	{
		if (!FMath::IsFinite(RawDeltaDeg))
		{
			return 0.0f;
		}
		if (!bAllowBlur || !FMath::IsFinite(AbsOmegaRadS) || AbsOmegaRadS <= WheelBlurSpinClampStartOmega)
		{
			return RawDeltaDeg;
		}
		const float BlurAlpha = ComputeWheelBlurAlpha(AbsOmegaRadS);
		// Smoothly damp raw angular delta down to a tiny phase drift (<= 3.5 deg/step) as the
		// non-spinning radial-blur disc takes over visual spoke energy.
		const float SafeSign = (RawDeltaDeg >= 0.0f) ? 1.0f : -1.0f;
		const float ClampedAbs = FMath::Min(FMath::Abs(RawDeltaDeg), WheelBlurMaxVisualStepDeg);
		return FMath::Lerp(RawDeltaDeg, SafeSign * ClampedAbs, BlurAlpha);
	}

	// Evaluates the physical optical profile for the active camera mode, FOV, target distance, speed,
	// and active DLSS-G Frame Generation multiplier (0/1 = native, 2 = 2x FG, 3/4 = 3x/4x MFG).
	inline FCameraOpticalProfile ResolveCameraOpticalProfile(
		ECameraOpticalMode Mode,
		float HorizontalFovDeg,
		float FocusDistanceCm,
		float FocusSpeedMps,
		bool bFrozenOrStability,
		TourSettings::EQualityPreset Quality = TourSettings::EQualityPreset::Epic,
		int32 FrameGenMultiplier = 0,
		bool bAllowTelephotoDof = true)
	{
		FCameraOpticalProfile Out;
		Out.Mode = Mode;
		Out.FocalLengthMm = ComputeFocalLengthMmFromHfov(HorizontalFovDeg);
		Out.SensorWidthMm = FullFrameSensorWidthMm;
		Out.VignetteIntensity = DefaultChaseVignette;
		Out.BloomIntensityScale = 1.0f;

		if (bFrozenOrStability
			|| Mode == ECameraOpticalMode::Showroom
			|| Mode == ECameraOpticalMode::CircuitShowcase
			|| Mode == ECameraOpticalMode::FrozenCapture)
		{
			Out.ShutterSpeedSec = 0.0f;
			Out.MotionBlurAmount = 0.0f;
			Out.MotionBlurMaxPct = 0.0f;
			Out.bEnableTelephotoDof = false;
			Out.FocalDistanceCm = 0.0f;
			return Out;
		}

		// Quality preset disables motion blur strictly on Low (matches PostProcessQuality@0 r.MotionBlurQuality=0).
		const bool bQualityAllowsBlur = (Quality != TourSettings::EQualityPreset::Low);
		const float SafeSpeedMps = FMath::IsFinite(FocusSpeedMps) ? FMath::Max(0.0f, FocusSpeedMps) : 0.0f;
		// Smooth ramp [1..6 m/s] avoids stationary grid-launch velocity jitter while engaging immediately off the line.
		const float SpeedGate = FMath::SmoothStep(MinMotionBlurSpeedMps, 6.0f, SafeSpeedMps);

		float BaseShutterSec = 0.0f;
		float BaseMaxPct = 0.0f;
		bool bTvTelephotoCandidate = false;
		switch (Mode)
		{
		case ECameraOpticalMode::ChaseClose:
			BaseShutterSec = ChaseCloseShutterSpeedSec;
			BaseMaxPct = ChaseCloseMaxBlurPct;
			break;
		case ECameraOpticalMode::ChaseFar:
			BaseShutterSec = ChaseFarShutterSpeedSec;
			BaseMaxPct = ChaseFarMaxBlurPct;
			break;
		case ECameraOpticalMode::Hood:
			BaseShutterSec = HoodShutterSpeedSec;
			BaseMaxPct = HoodMaxBlurPct;
			break;
		case ECameraOpticalMode::Roof:
			BaseShutterSec = RoofShutterSpeedSec;
			BaseMaxPct = RoofMaxBlurPct;
			break;
		case ECameraOpticalMode::Onboard:
			BaseShutterSec = OnboardShutterSpeedSec;
			BaseMaxPct = OnboardMaxBlurPct;
			break;
		case ECameraOpticalMode::Bumper:
			BaseShutterSec = BumperShutterSpeedSec;
			BaseMaxPct = BumperMaxBlurPct;
			break;
		case ECameraOpticalMode::TvFrontApproach:
			BaseShutterSec = TvFrontApproachShutterSpeedSec;
			BaseMaxPct = TvFrontApproachMaxBlurPct;
			bTvTelephotoCandidate = true;
			Out.VignetteIntensity = TvTelephotoVignette;
			Out.BloomIntensityScale = TvTelephotoBloomMultiplier;
			break;
		case ECameraOpticalMode::TvApexPan:
			BaseShutterSec = TvApexPanShutterSpeedSec;
			BaseMaxPct = TvApexPanMaxBlurPct;
			bTvTelephotoCandidate = true;
			Out.VignetteIntensity = TvTelephotoVignette;
			Out.BloomIntensityScale = TvTelephotoBloomMultiplier;
			break;
		case ECameraOpticalMode::TvRearReceding:
			BaseShutterSec = TvRearRecedingShutterSpeedSec;
			BaseMaxPct = TvRearRecedingMaxBlurPct;
			bTvTelephotoCandidate = true;
			Out.VignetteIntensity = TvTelephotoVignette;
			Out.BloomIntensityScale = 1.05f;
			break;
		case ECameraOpticalMode::TvElevatedSweep:
			BaseShutterSec = TvElevatedSweepShutterSpeedSec;
			BaseMaxPct = TvElevatedSweepMaxBlurPct;
			bTvTelephotoCandidate = false;
			Out.VignetteIntensity = 0.14f;
			break;
		case ECameraOpticalMode::TvLowKerb:
			BaseShutterSec = TvLowKerbShutterSpeedSec;
			BaseMaxPct = TvLowKerbMaxBlurPct;
			bTvTelephotoCandidate = true;
			Out.VignetteIntensity = TvTelephotoVignette;
			Out.BloomIntensityScale = 1.06f;
			break;
		default:
			break;
		}

		if (bQualityAllowsBlur && SpeedGate > 1.e-4f)
		{
			const float FgScale = ComputeFrameGenShutterScale(FrameGenMultiplier);
			Out.ShutterSpeedSec = BaseShutterSec * SpeedGate * FgScale;
			Out.MotionBlurAmount = ComputeMotionBlurAmountFromShutter(Out.ShutterSpeedSec, MotionBlurTargetFps);
			Out.MotionBlurMaxPct = BaseMaxPct * FgScale;
		}

		// Focal-length-coupled conservative TV telephoto Depth of Field:
		// keeps focus car and wheel-to-wheel rivals crisp while softly compressing distant backgrounds.
		const bool bQualityAllowsDof = bAllowTelephotoDof
			&& (Quality != TourSettings::EQualityPreset::Low && Quality != TourSettings::EQualityPreset::Medium);
		const float SafeDistCm = FMath::IsFinite(FocusDistanceCm) ? FocusDistanceCm : 0.0f;
		if (bTvTelephotoCandidate && bQualityAllowsDof
			&& HorizontalFovDeg <= TelephotoDofMaxHfovDeg
			&& SafeDistCm >= TelephotoDofMinDistCm)
		{
			const float TeleAlpha = FMath::Clamp(
				(TelephotoDofMaxHfovDeg - HorizontalFovDeg) / FMath::Max(TelephotoDofMaxHfovDeg - TelephotoDofFullHfovDeg, 1.0f),
				0.0f, 1.0f);
			const float CloseGuardAlpha = 1.0f - FMath::SmoothStep(TelephotoDofMinDistCm, TelephotoDofCloseGuardDistCm, SafeDistCm);
			const float EffectiveMinFstop = FMath::Lerp(TelephotoMinFstop, TelephotoCloseMinFstop, CloseGuardAlpha);
			Out.bEnableTelephotoDof = true;
			Out.FocalDistanceCm = SafeDistCm;
			Out.ApertureFstop = FMath::Lerp(TelephotoMaxFstop, EffectiveMinFstop, TeleAlpha);
		}

		return Out;
	}

	// Evaluates restrained Morning / Dusk directional canopy light shafts (strictly OFF at Noon,
	// Overcast, Rain, Showroom, CircuitShowcase, Low/Med/High, and RenderStability).
	inline FLightShaftProfile ResolveCanopyLightShaftProfile(
		float SunPitchDeg,
		TourAtmosphere::ETourResolvedWeatherState WeatherState,
		bool bInShowroom,
		bool bInCircuitShowcase,
		bool bFrozenOrStability,
		TourSettings::EQualityPreset Quality = TourSettings::EQualityPreset::Epic)
	{
		FLightShaftProfile Out;
		const float SolarElevDeg = FMath::Abs(SunPitchDeg);
		const bool bQualityEligible =
			(Quality == TourSettings::EQualityPreset::Epic
				|| Quality == TourSettings::EQualityPreset::Cinematic
				|| Quality == TourSettings::EQualityPreset::EngineDefault);
		const bool bWeatherClear = (WeatherState == TourAtmosphere::ETourResolvedWeatherState::Clear);
		const bool bWeatherCloudy = (WeatherState == TourAtmosphere::ETourResolvedWeatherState::Cloudy);

		if (bInShowroom || bInCircuitShowcase || bFrozenOrStability
			|| !bQualityEligible
			|| (!bWeatherClear && !bWeatherCloudy)
			|| SolarElevDeg < LightShaftMinSolarElevDeg
			|| SolarElevDeg > LightShaftMaxSolarElevDeg)
		{
			return Out;
		}

		// Smooth elevation envelope peaking around 12 deg (Morning ~16 deg, Dusk ~9.5 deg).
		const float LowFade = FMath::SmoothStep(LightShaftMinSolarElevDeg, LightShaftPeakSolarElevDeg, SolarElevDeg);
		const float HighFade = 1.0f - FMath::SmoothStep(LightShaftPeakSolarElevDeg, LightShaftMaxSolarElevDeg, SolarElevDeg);
		const float ElevWeight = FMath::Clamp(FMath::Min(LowFade, HighFade) * 1.15f, 0.25f, 1.0f);

		Out.bEnableOcclusion = true;
		Out.OcclusionMaskDarkness = (bWeatherClear ? LightShaftClearOcclusionDark : LightShaftCloudyOcclusionDark) * ElevWeight;
		Out.OcclusionDepthRangeCm = LightShaftOcclusionDepthCm;

		// Only enable restrained light-shaft bloom on Clear low-angle sky (Cloudy Dusk stays occlusion-only
		// to strictly protect Item 553 Dusk+Cloudy non-whiteout invariants).
		if (bWeatherClear)
		{
			Out.bEnableBloom = true;
			Out.BloomScale = LightShaftClearBloomScale * ElevWeight;
			Out.BloomThreshold = LightShaftClearBloomThreshold;
			Out.BloomMaxBrightness = LightShaftClearBloomMaxBright;
		}
		return Out;
	}

	// Evaluates progressive stint grime & brake-dust accumulation deltas (strictly 0 in Showroom/Frozen).
	inline void AccumulateStintWear(
		float DeltaSeconds,
		float SpeedMps,
		float GlobalWetness,
		float PeakBrakeDiscTempNorm,
		bool bShowroomOrFrozen,
		float& InOutStintGrime01,
		float& InOutBrakeDust01)
	{
		if (bShowroomOrFrozen)
		{
			InOutStintGrime01 = 0.0f;
			InOutBrakeDust01 = 0.0f;
			return;
		}
		if (!FMath::IsFinite(DeltaSeconds) || DeltaSeconds <= 0.0f)
		{
			return;
		}
		const float SafeSpeedMps = FMath::IsFinite(SpeedMps) ? FMath::Clamp(SpeedMps, 0.0f, 130.0f) : 0.0f;
		const float SafeWet = FMath::IsFinite(GlobalWetness) ? FMath::Clamp(GlobalWetness, 0.0f, 1.0f) : 0.0f;
		const float DistKm = (SafeSpeedMps * DeltaSeconds) * 0.001f;
		const float RatePerKm = FMath::Lerp(StintGrimeAccumPerKmDry, StintGrimeAccumPerKmWet, SafeWet);
		InOutStintGrime01 = FMath::Clamp(InOutStintGrime01 + DistKm * RatePerKm, 0.0f, StintGrimeMaxLevel);

		const float SafeDisc = FMath::IsFinite(PeakBrakeDiscTempNorm) ? FMath::Clamp(PeakBrakeDiscTempNorm, 0.0f, 1.0f) : 0.0f;
		if (SafeDisc > 0.05f && SafeSpeedMps > 2.0f)
		{
			InOutBrakeDust01 = FMath::Clamp(
				InOutBrakeDust01 + DeltaSeconds * SafeDisc * BrakeDustAccumPerHotBrakeSec,
				0.0f, BrakeDustMaxLevel);
		}
	}
}
