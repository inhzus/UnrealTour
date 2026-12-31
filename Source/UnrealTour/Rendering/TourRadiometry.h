#pragma once

#include "CoreMinimal.h"

/**
 * TourRadiometry — Visuals 3.0 Wave 1 Physical Radiometry & Luminance Authority.
 *
 * Single source of physically grounded SI solar, atmospheric, exposure, and luminaire
 * constants for UnrealTour. All direct sunlight, diffuse sky illuminance, camera EV100,
 * Showroom softboxes, automotive headlamps/taillights, FIA start-gantry LEDs, and exhaust
 * backfire radiance are defined in real SI units (lux, candelas, cd/m^2, EV100) and mapped
 * to UE 5.9's normalized scene-referred daylight anchor via one named constant
 * (PhysicalLuxToEngineScale), eliminating empirical multiplier sprawl while preserving
 * FP16 scene-color precision and cross-circuit venue/particle emissive parity.
 */
namespace TourRadiometry
{
	// =========================================================================
	// 1. Solar & Atmospheric Physical Constants (SI)
	// =========================================================================
	inline constexpr float ExtraterrestrialSolarLux   = 127500.0f; // lx, top-of-atmosphere solar illuminance constant
	inline constexpr float ReferencePhysicalNoonLux   =  96000.0f; // lx, clear midday direct solar illuminance at sea level
	inline constexpr float ReferenceEngineNoonLux     =     11.4f; // UE directional-light daylight anchor (EV_engine ~= 0)
	inline constexpr float PhysicalLuxToEngineScale   = ReferenceEngineNoonLux / ReferencePhysicalNoonLux; // 1.1875e-4
	inline constexpr float EngineToPhysicalLuxScale   = ReferencePhysicalNoonLux / ReferenceEngineNoonLux; // 8421.0526
	inline constexpr float EngineEV100Offset          = -13.0397f; // log2(PhysicalLuxToEngineScale)

	// ISO 100 reflected-light meter constant K = 12.5 cd*s/m^2; 18% middle grey Lambertian diffuse card.
	inline constexpr float StandardReflectance18Pct   = 0.18f;
	inline constexpr float Iso100MeterConstantK       = 12.5f;
	inline constexpr float ReferenceNoonClearEV100    = 14.85f;    // EV100, clear midday daylight reference

	// Nominal atmospheric optical depth (turbidity tau) & cloud optical transmittance
	inline constexpr float NominalClearTurbidity      = 0.215f;    // Beer-Lambert broadband optical depth (clean temperate air)
	inline constexpr float ClearCloudTransmittance    = 1.00f;
	inline constexpr float CloudyCloudTransmittance   = 0.78f;
	inline constexpr float OvercastCloudTransmittance = 0.345f;
	inline constexpr float LightRainCloudTransmittance = 0.26f;
	inline constexpr float HeavyRainCloudTransmittance = 0.18f;

	// Visuals 3.1A: Native UE 5.9 ACES filmic highlight desaturation (AgX-like smooth rolloff on
	// 820 degC glowing brake rotors, exhaust backfire cores, and tail lamps at +0.00 ms; preserves
	// Showroom <= 0.05% highlight clipping and Dusk non-whiteout invariants).
	inline constexpr float FilmicExpandGamut          = 0.20f;
	inline constexpr float FilmicBlueCorrection       = 0.20f;

	// =========================================================================
	// 2. Physical SI -> UE Normalized Engine Luminance Conversions
	// =========================================================================
	inline constexpr float PhysicalLuxToEngine(float PhysicalLux)
	{
		return PhysicalLux * PhysicalLuxToEngineScale;
	}

	inline constexpr float PhysicalCandelasToEngine(float PhysicalCandelas)
	{
		return PhysicalCandelas * PhysicalLuxToEngineScale;
	}

	inline constexpr float PhysicalNitsToEngine(float PhysicalCdPerM2)
	{
		return PhysicalCdPerM2 * PhysicalLuxToEngineScale;
	}

	// =========================================================================
	// 3. Kasten-Young (1989) Optical Airmass & Beer-Lambert Solar Solver
	// =========================================================================

	// Computes relative optical airmass m(elevation) valid across [-4 deg, 90 deg].
	inline float ComputeKastenYoungAirmass(float SolarElevationDeg)
	{
		const float Elev = FMath::Clamp(SolarElevationDeg, -4.0f, 90.0f);
		const float SinEl = FMath::Sin(FMath::DegreesToRadians(FMath::Max(Elev, 0.25f)));
		const float Denom = SinEl + 0.50572f * FMath::Pow(FMath::Max(Elev, 0.25f) + 6.07995f, -1.6364f);
		const float Airmass = 1.0f / FMath::Max(Denom, 0.025f);
		// Smooth civil-twilight extinction ramp below +0.25 deg horizon
		if (Elev < 0.25f)
		{
			const float BelowDeg = 0.25f - Elev;
			return FMath::Min(Airmass * (1.0f + BelowDeg * 1.8f), 40.0f);
		}
		return FMath::Clamp(Airmass, 1.0f, 38.0f);
	}

	// Direct beam solar illuminance at ground level in true SI lux (for incident EV100 & telemetry).
	inline float ComputeDirectSolarIlluminanceLux(
		float SolarElevationDeg,
		float AtmosphericTurbidity = NominalClearTurbidity,
		float CloudTransmittance = ClearCloudTransmittance)
	{
		const float Elev = FMath::Clamp(SolarElevationDeg, -4.0f, 90.0f);
		if (Elev <= -3.5f)
		{
			return 0.0f;
		}
		const float Airmass = ComputeKastenYoungAirmass(Elev);
		const float SafeTau = FMath::Clamp(AtmosphericTurbidity, 0.12f, 0.65f);
		const float SafeTrans = FMath::Clamp(CloudTransmittance, 0.02f, 1.0f);
		const float HorizonFade = FMath::SmoothStep(-3.5f, 3.0f, Elev);
		// Beer-Lambert attenuation: standard midday (48 deg, tau=0.215, clear) yields ~95,500 lux.
		const float DirectLux = ExtraterrestrialSolarLux * FMath::Exp(-SafeTau * Airmass) * SafeTrans * HorizonFade;
		return FMath::Clamp(DirectLux, 0.0f, ExtraterrestrialSolarLux);
	}

	// Top-of-canopy beam illuminance for UE 5.9 UDirectionalLightComponent with bAtmosphereSunLight=true.
	// Because USkyAtmosphereComponent already evaluates GPU Rayleigh/Mie transmittance along the solar ray,
	// applying only residual broadband aerosol turbidity + cloud transmittance avoids double-attenuating
	// low-elevation Morning/Dusk/Golden-Hour sunlight while remaining 100% continuous in elevation.
	inline float ComputeAtmosphereSunEngineLux(
		float SolarElevationDeg,
		float AtmosphericTurbidity = NominalClearTurbidity,
		float CloudTransmittance = ClearCloudTransmittance)
	{
		const float Elev = FMath::Clamp(SolarElevationDeg, -4.0f, 90.0f);
		if (Elev <= -3.5f)
		{
			return 0.0f;
		}
		constexpr float RefNoonAirmass = 1.344f; // m(48 deg)
		const float Airmass = ComputeKastenYoungAirmass(Elev);
		const float ResidualAerosolTau = FMath::Clamp(AtmosphericTurbidity * 0.395f, 0.05f, 0.18f);
		const float TurbidityRatio = FMath::Clamp(NominalClearTurbidity / FMath::Max(AtmosphericTurbidity, 0.12f), 0.85f, 1.15f);
		const float SafeTrans = FMath::Clamp(CloudTransmittance, 0.02f, 1.0f);
		const float HorizonFade = FMath::SmoothStep(-3.5f, 2.5f, Elev);
		const float BeamPhysicalLux = ReferencePhysicalNoonLux
			* FMath::Pow(TurbidityRatio, 0.25f)
			* FMath::Exp(-ResidualAerosolTau * FMath::Max(0.0f, Airmass - RefNoonAirmass))
			* SafeTrans
			* HorizonFade;
		return PhysicalLuxToEngine(BeamPhysicalLux);
	}

	// Diffuse sky dome horizontal illuminance in true SI lux (Perez / CIE overcast-to-clear approximation).
	inline float ComputeDiffuseSkyIlluminanceLux(
		float SolarElevationDeg,
		float CloudCoverageFrac)
	{
		const float Elev = FMath::Clamp(SolarElevationDeg, -4.0f, 90.0f);
		const float SinEl = FMath::Max(FMath::Sin(FMath::DegreesToRadians(FMath::Max(Elev, 0.0f))), 0.02f);
		const float Cov = FMath::Clamp(CloudCoverageFrac, 0.0f, 1.0f);
		// Clear zenith-to-horizon Rayleigh sky ~16,000 lux at 48 deg; thin/thick clouds shift energy from direct to diffuse.
		const float ClearSkyLux = 21500.0f * FMath::Pow(SinEl, 0.65f);
		const float OvercastSkyLux = 26000.0f * FMath::Pow(SinEl, 0.78f);
		const float TwilightFloorLux = 420.0f * FMath::SmoothStep(-4.0f, 4.0f, Elev);
		return FMath::Lerp(ClearSkyLux, OvercastSkyLux, Cov) + TwilightFloorLux;
	}

	// Standard incident exposure value EV100 = log2(E_total * 0.18 / (pi * 0.125)).
	inline float ComputeIncidentEV100(float DirectSunLux, float DiffuseSkyLux, float SolarElevationDeg)
	{
		const float SinEl = FMath::Max(FMath::Sin(FMath::DegreesToRadians(FMath::Clamp(SolarElevationDeg, 1.0f, 90.0f))), 0.04f);
		const float HorizontalLux = FMath::Max(DirectSunLux * SinEl + DiffuseSkyLux, 1.0f);
		const float ReflectedMidGreyNits = HorizontalLux * StandardReflectance18Pct / UE_PI;
		// EV100 = log2(L_mid * 100 / K) = log2(L_mid * 8.0)
		return FMath::Log2(FMath::Max(ReflectedMidGreyNits * (100.0f / Iso100MeterConstantK), 1.e-3f));
	}

	// Continuous solar disc chromaticity derived physically from optical airmass Rayleigh extinction.
	inline FLinearColor ComputeSolarChromaticity(float SolarElevationDeg, float CloudTransmittance)
	{
		const float Airmass = ComputeKastenYoungAirmass(SolarElevationDeg);
		// Normalized optical path excess above midday (m_noon ~= 1.34): red transmits strongly, blue scatters out.
		const float PathExcess = FMath::Clamp((Airmass - 1.30f) / 4.8f, 0.0f, 1.0f);
		const FLinearColor ClearColor(
			1.0f,
			FMath::Lerp(0.985f, 0.735f, FMath::Pow(PathExcess, 0.85f)),
			FMath::Lerp(0.955f, 0.475f, FMath::Pow(PathExcess, 0.78f)));
		// Cloud scattering neutralizes direct solar chroma toward cool grey-white as transmittance drops.
		const float Neutralize = FMath::Clamp(1.0f - CloudTransmittance, 0.0f, 1.0f) * 0.65f;
		const FLinearColor OvercastTint(0.93f, 0.955f, 0.99f);
		return FMath::Lerp(ClearColor, OvercastTint, Neutralize);
	}

	// Physically derived lower-hemisphere ground-albedo bounce color for SkyLight.
	// Replaces hardcoded flat RGB tables with circuit-specific surface reflectance scaled by solar elevation & cloud cover.
	// Calibrated so Noon Clear (Elev >= 48 deg, Cov = 0.15) preserves exact CircuitGroundAlbedo while Dusk/Overcast darken monotonically.
	inline FLinearColor ComputeGroundBounceColor(
		const FLinearColor& CircuitGroundAlbedo,
		float SolarElevationDeg,
		float CloudCoverageFrac)
	{
		const float Elev01 = FMath::Clamp((SolarElevationDeg - 6.0f) / 42.0f, 0.0f, 1.0f);
		const float CovExcess = FMath::Clamp((CloudCoverageFrac - 0.15f) / 0.85f, 0.0f, 1.0f);
		// Lower sun + heavy cloud cover reduce ground irradiance and shift bounce subtly cooler.
		const float IrradianceScale = FMath::Lerp(0.70f, 1.00f, Elev01) * FMath::Lerp(1.00f, 0.72f, CovExcess);
		const FLinearColor CoolShift = FMath::Lerp(
			FLinearColor(0.95f, 0.96f, 1.06f),
			FLinearColor(1.00f, 1.00f, 1.00f),
			Elev01);
		return FLinearColor(
			FMath::Clamp(CircuitGroundAlbedo.R * IrradianceScale * CoolShift.R, 0.08f, 0.24f),
			FMath::Clamp(CircuitGroundAlbedo.G * IrradianceScale * CoolShift.G, 0.08f, 0.24f),
			FMath::Clamp(CircuitGroundAlbedo.B * IrradianceScale * CoolShift.B, 0.08f, 0.24f),
			1.0f);
	}

	// =========================================================================
	// 4. UE 5.9 Local Exposure Spatial Tone Mapping Constants (Hybrid P0-1)
	// =========================================================================
	// Asymmetric Local Exposure: Noon relaxes highlight/shadow compression (0.94/0.92) so clear midday
	// sunlit tarmac lines, kerbs, and car specular peaks reach p95 ~205-230 with deep cool shadows;
	// Dusk applies deeper localized shadow recovery (0.72) with wider luma blend (0.70) to rescue crushed
	// rear diffusers without flattening golden-hour sky highlights.
	inline constexpr float OnTrackLocalExposureHighlightContrast  = 0.94f;
	inline constexpr float OnTrackLocalExposureShadowContrast     = 0.92f;
	inline constexpr float DuskLocalExposureHighlightContrast     = 0.90f;
	inline constexpr float DuskLocalExposureShadowContrast        = 0.72f;
	inline constexpr float DuskLocalExposureBlurredLumaBlend      = 0.70f;
	inline constexpr float RainLocalExposureShadowContrast        = 0.82f; // preserves wet tarmac detail without gray mud
	inline constexpr float OnTrackLocalExposureBlurredLumaBlend   = 0.60f;
	inline constexpr float OnTrackLocalExposureDetailStrength     = 1.00f;

	// Hybrid P0-1: Physically gate dry-weather headlamp tarmac SpotLight throw by solar elevation.
	// When the sun is still +9..+10.5 deg above the horizon in sunlit golden-hour Dusk, LED headlamp lenses
	// glow cleanly while ground-cone throw attenuates ~88% (zero artificial white ovals on sunlit asphalt).
	// Below +4 deg twilight or on wet/rainy surfaces, full endurance low-beam candelas remain active.
	inline float ComputeDryHeadlightSolarAtten(float SolarElevationDeg)
	{
		const float Elev = FMath::IsFinite(SolarElevationDeg) ? SolarElevationDeg : 9.5f;
		return FMath::Lerp(1.0f, 0.12f, FMath::SmoothStep(3.5f, 8.5f, Elev));
	}

	// Hybrid P0-1: Soften dry-Dusk M_ContactAO peak opacity at low solar elevation (+6..+15 deg)
	// so BaseColor darkening never stacks with dark VSM shadows to crush rear diffusers to p5 <= 3.
	// Preserves exact 1.0 in Noon, Morning, Showroom, and all Wet/Rain conditions.
	inline float ComputeDryDuskContactAOScale(float SolarElevationDeg, float GlobalWetness)
	{
		if (GlobalWetness > 0.08f)
		{
			return 1.0f;
		}
		const float Elev = FMath::IsFinite(SolarElevationDeg) ? SolarElevationDeg : 48.0f;
		const float DuskZone = 1.0f - FMath::SmoothStep(8.0f, 16.0f, Elev);
		return FMath::Lerp(1.0f, 0.58f, DuskZone);
	}

	inline constexpr float ShowroomLocalExposureHighlightContrast = 0.94f; // subtle highlight guard (preserves 0% clip)
	inline constexpr float ShowroomLocalExposureShadowContrast    = 0.94f; // retains deep wheel-arch & basalt studio contrast
	inline constexpr float ShowroomLocalExposureBlurredLumaBlend  = 0.55f;
	inline constexpr float ShowroomLocalExposureDetailStrength    = 1.00f;

	// =========================================================================
	// 5. Physical SI Luminaire Constants (Showroom, Vehicle, Gantry, Exhaust)
	// =========================================================================
	// Automotive Studio Softboxes (Showroom Gallery, Candelas SI -> calibrated to 0% highlight clip)
	inline constexpr float ShowroomOverheadSoftboxPhysicalCd = 202105.0f; // -> 24.0 engine cd
	inline constexpr float ShowroomKeySoftboxPhysicalCd      = 147368.0f; // -> 17.5 engine cd
	inline constexpr float ShowroomRimSoftboxPhysicalCd      = 185263.0f; // -> 22.0 engine cd

	// FIA GT3 Endurance LED Headlamps (physical candelas per lamp, inverse-squared falloff)
	inline constexpr float FocusHeadlightDryMinPhysicalCd    =  378947.0f;  // ->  45.0 engine cd (grounded Dusk low-beam)
	inline constexpr float FocusHeadlightDryMaxPhysicalCd    =  547368.0f;  // ->  65.0 engine cd
	inline constexpr float FocusHeadlightWetMinPhysicalCd    =  968421.0f;  // -> 115.0 engine cd (light rain road illumination)
	inline constexpr float FocusHeadlightWetMaxPhysicalCd    = 1768421.0f;  // -> 210.0 engine cd (heavy rain road illumination)
	inline constexpr float RivalHeadlightDryDuskPhysicalCd   =  303158.0f;  // ->  36.0 engine cd (nearest 3 rivals at Dusk)
	inline constexpr float RivalHeadlightWetPhysicalCd       =  715789.0f;  // ->  85.0 engine cd (nearest 3 rivals in Rain)

	// FIA GT3 Rear Taillight & 4 Hz Rain-Light Reflection Bars (physical candelas)
	inline constexpr float RearBrakeRectPeakPhysicalCd       =   35368.0f;  // -> 4.20 engine cd (wet asphalt specular bar)
	inline constexpr float RearBrakeRectDryDuskPhysicalCd    =   18526.0f;  // -> 2.20 engine cd (subtle dry-dusk braking tarmac bounce)
	inline constexpr float RearRainStrobePeakPhysicalCd      =   15158.0f;  // -> 1.80 engine cd (4 Hz FIA strobe)

	// FIA Overhead Start-Gantry LED Lenses (physical surface luminance cd/m^2 / nits)
	inline constexpr float StartGantryRedLitPhysicalNits     = 117895.0f;   // -> 14.0 engine glow
	inline constexpr float StartGantryGreenLitPhysicalNits   = 109474.0f;   // -> 13.0 engine glow

	// Exhaust Backfire Plume Core/Tail Luminance (physical nits & bounce candelas)
	inline constexpr float ExhaustCoreBasePhysicalNits       =  79158.0f;   // ->  9.4 engine radiance
	inline constexpr float ExhaustTailBasePhysicalNits       =  37895.0f;   // ->  4.5 engine radiance
	inline constexpr float ExhaustBounceBasePhysicalCd       =   6737.0f;   // ->  0.80 engine cd
}
