#pragma once

#include "CoreMinimal.h"
#include "../Rendering/TourRadiometry.h"
#include "TourVehicleTypes.h"
#include "GameFramework/Actor.h"
#include "TourCarBody.generated.h"

namespace TourVehicleRegistry { struct FVehicleEntry; struct FVehiclePaintDescriptor; struct FTourWiperSpec; }
namespace TourExhaustBackfire { struct FTourExhaustBackfireTelemetry; }
class UProceduralMeshComponent;
class UStaticMeshComponent;
class UMaterialInterface;
class UMaterialInstanceDynamic;
class UPointLightComponent;
class URectLightComponent;
class USpotLightComponent;
class UTexture;
class UTourExhaustBackfireComponent;
class UTourVfxQuadMeshComponent;

/** Cosmetic race body. The owning pawn supplies wheel pose and all physical motion. */
UCLASS()
class UNREALTOUR_API ATourCarBody : public AActor
{
	GENERATED_BODY()

public:
	ATourCarBody();
	const FTourWheelLayout& Layout() const;
	bool IsGT3() const;
	bool IsKestrel() const { return bKestrel; }
	const TourVehicleRegistry::FVehicleEntry& Vehicle() const;
	// Optional pre-BeginPlay override (e.g. from Main Menu selection/showroom).
	void SetRequestedVehicle(const TourVehicleRegistry::FVehicleEntry* Entry) { RequestedEntry = Entry; }
	// Extra height above the forward hood mount to see past the SU7 roof and lidar.
	double RearSightlineLift() const;

	// Pure wheel + caliper kinematic rotation helper (chassis-local):
	// Steer (Z) -> Camber (X, negative = wheel top leans inboard) -> Spin (Y).
	// Spinning last keeps the tire rotating around its cambered hub axle with zero wobble
	// while the caliper tilts with the upright so the rotor stays centered in the slot.
	static void ComputeWheelAndCaliperRotation(int32 Index, float SteerDegrees, float SpinDegrees,
		float CamberDegrees, FQuat& OutWheelRot, FQuat& OutCaliperRot);

	// Performance 1.0 (P1.0-A): Named LOD, shadow-proxy, and distance-tier constants (zero magic numbers).
	static constexpr float CarBodyTickIntervalSec = 0.10f;            // 10 Hz distance-tier & hygiene polling
	static constexpr int32 ShowroomHeroForcedLodModel = 1;            // 1-based UE ForcedLodModel -> lossless LOD0
	static constexpr int32 TrackShellHeroCloseMinLodIndex = 1;        // 0-based LOD1 -> locks raster & HWRT BLAS
	static constexpr int32 TrackShellHeroCloseForcedLodModel = 2;     // 1-based -> LOD1
	static constexpr int32 TrackShellDistantMidForcedLodModel = 3;    // 1-based -> LOD2
	static constexpr int32 TrackShellDistantFarForcedLodModel = 4;    // 1-based -> LOD3
	static constexpr int32 TrackShellShadowProxyMinLodIndex = 1;      // 0-based LOD1 -> matches rendered shell LOD (0 mm self-shadow acne)
	static constexpr int32 TrackWheelAutoLodModel = 0;                // 0 -> screen-size automatic LOD for close wheels
	static constexpr int32 TrackWheelDistantMidForcedLodModel = 2;    // 1-based -> LOD1
	static constexpr int32 TrackWheelDistantFarForcedLodModel = 3;    // 1-based -> LOD2
	static constexpr double RivalDetailEnterMidDistCm = 3500.0;       // 35.0 m -> enter DistantMid (hysteresis upper)
	static constexpr double RivalDetailExitMidDistCm = 3000.0;        // 30.0 m -> return HeroClose (hysteresis lower)
	static constexpr double RivalDetailEnterFarDistCm = 6500.0;       // 65.0 m -> enter DistantFar
	static constexpr double RivalDetailExitFarDistCm = 5800.0;        // 58.0 m -> return DistantMid
	// Item 554: Telephoto TV FOV-normalized detail distance (75 deg chase = 1.0x, clamped [0.25, 1.25]).
	static constexpr float ReferenceChaseHorizontalFovDeg = 75.0f;    // Reference chase HFOV (scale = 1.0)
	static constexpr float MinDetailFovDeg = 15.0f;                   // Minimum clamped camera HFOV
	static constexpr float MaxDetailFovDeg = 120.0f;                  // Maximum clamped camera HFOV
	static constexpr double MinDetailFovDistScale = 0.25;             // Telephoto distance scale floor (<= 4x zoom)
	static constexpr double MaxDetailFovDistScale = 1.25;             // Wide-angle distance scale ceiling
	static constexpr double RivalWheelHWRTDisableDistCm = 1800.0;     // 18.0 m -> disable rotating wheel/caliper HWRT
	static constexpr double RivalWheelHWRTEnableDistCm = 1500.0;      // 15.0 m -> re-enable wheel/caliper HWRT
	// Performance 1.1 (P1.1-C1): Non-focus rival wheel LOD1 hysteresis (cm; < 2 mm rolling-radius delta).
	static constexpr double RivalWheelLod1DistCm = 1500.0;            // 15.0 m -> step rival wheels to LOD1
	static constexpr double RivalWheelLod1ExitDistCm = 1200.0;        // 12.0 m -> restore auto LOD0 (hysteresis)
	static constexpr double RivalCaliperHideDistCm = 3000.0;          // 30.0 m -> hide sub-pixel brake calipers
	static constexpr double RivalCaliperShowDistCm = 2600.0;          // 26.0 m -> restore brake calipers
	// Wave 2.2B (B2): Wheel shadow distance policy for distant non-focus rivals (shell shadow + ContactAO cover wheelwell).
	static constexpr double RivalWheelShadowDisableDistCm = 3000.0;   // 30.0 m -> disable distant rival wheel VSM shadows
	static constexpr double RivalWheelShadowEnableDistCm = 2600.0;    // 26.0 m -> restore wheel VSM shadows (hysteresis)
	static constexpr int32 DedicatedShadowProxyMinTris = 10000;       // Dedicated watertight GT3 shadow proxy floor
	static constexpr int32 DedicatedShadowProxyMaxTris = 15000;       // Dedicated watertight GT3 shadow proxy ceiling
	static constexpr double ContactAOFadeStartDistCm = 1500.0;        // 15.0 m -> start fading moving rival ContactAO
	static constexpr double ContactAOFadeSpanDistCm = 2000.0;         // 20.0 m fade span (15..35 m)
	static constexpr double ContactAOFadeMinSpeedMps = 4.0;           // 4.0 m/s -> stationary/launch cars stay 1.0
	static constexpr double ContactAOFadeSpanSpeedMps = 21.0;         // 21.0 m/s fade span (4..25 m/s)
	static constexpr double MetersToCentimeters = 100.0;              // SI meters -> Unreal cm
	static constexpr float MaxWheelCamberClampDeg = 15.0f;            // Physical camber clamp in degrees
	static constexpr float StaticCamberOverrideThresholdDeg = 90.0f;  // Threshold selecting static vehicle camber
	static constexpr const TCHAR* OpaqueShadowOnlyMaterialPath =
		TEXT("/Game/Surface/M_GalleryMetal.M_GalleryMetal");          // Opaque single-sided 0-tex depth-only shadow mat
	// Perf 2.3 Wave 2.3A (Pillar 2.3-A2): Shared lightweight 72-tri wheel radial-blur disc mesh & layout ratios.
	static constexpr const TCHAR* WheelRadialBlurDiscMeshPath =
		TEXT("/Game/Vehicle/SM_WheelRadialBlurDisc.SM_WheelRadialBlurDisc");
	static constexpr float WheelBlurDiscBaseRadiusCm = 100.0f;        // cm, canonical SM_WheelRadialBlurDisc outer radius
	static constexpr float WheelBlurDiscOuterRadiusRatio = 0.67f;     // covers forged spokes inside tire bead
	static constexpr float WheelBlurDiscMinOuterRadiusCm = 12.5f;     // cm, minimum visual spoke outer radius
	static constexpr float WheelBlurDiscOutboardWidthRatio = 0.36f;   // lateral hub-to-spoke-face fraction of tire width
	static constexpr float WheelBlurDiscMinVisibleAlpha = 0.01f;      // BlurAlpha threshold enabling wheel blur disc
	// Perf 2.3 Wave 2.3B (Pillar 2.3-B2): Wheel spin MID dirty threshold (0.5 rad/s = 0.4% of 120 rad/s full-blur range;
	// cuts redundant RenderThread SetScalarParameterValue commands 5x while triggering immediately on zero/blur crossings).
	static constexpr float WheelSpinMidDirtyEpsRadS = 0.5f;           // rad/s, wheel spin MID dirty epsilon

	// Shared opaque single-sided non-WPO material for Depth-Only shadow proxies (falls back to UE default surface).
	static UMaterialInterface* ResolveOpaqueShadowOnlyMaterial();
	// Assigns ResolveOpaqueShadowOnlyMaterial() to every non-translucent slot on Proxy, preserving translucent glass cutouts.
	static void ApplyOpaqueShadowOnlyMaterials(UStaticMeshComponent* Proxy, const UStaticMeshComponent* Source);
	// Returns true when any material slot on Source uses BLEND_Masked (worth decoupling onto an opaque Depth-Only shadow proxy).
	static bool HasAnyMaskedMaterialSlot(const UStaticMeshComponent* Source);

	UStaticMeshComponent* GetStaticShellComponent() const { return StaticShell.Get(); }
	UStaticMeshComponent* GetStaticShellShadowProxyComponent() const { return StaticShellShadowProxy.Get(); }
	UStaticMeshComponent* GetStaticWheelComponent(int32 Index) const { return (Index >= 0 && Index < 4) ? StaticWheels[Index].Get() : nullptr; }
	UStaticMeshComponent* GetStaticCaliperComponent(int32 Index) const { return (Index >= 0 && Index < 4) ? StaticCalipers[Index].Get() : nullptr; }
	bool IsUsingTrackShadowProxies() const { return bUsingTrackShadowProxies; }
	bool IsUsingDedicatedShadowProxyMesh() const { return bUsingDedicatedShadowProxyMesh; }
	bool AreCalipersVisible() const { return bCalipersVisible; }
	bool IsRivalWheelLod1Active() const { return bRivalWheelLod1Active; }
	bool AreWheelShadowsEnabled() const { return bWheelShadowsEnabled; }
	uint64 GetSkippedHiddenCaliperPoseWrites() const { return SkippedHiddenCaliperPoseWrites; }
	uint64 GetSkippedDistantWheelPoseWrites() const { return SkippedDistantWheelPoseWrites; }
	uint64 GetSkippedHiddenOrDistantWheelMidWrites() const { return SkippedHiddenOrDistantWheelMidWrites; }
	void SetCaliperVisibilityForTest(bool bShowCalipers) { ApplyWheelAndCaliperHygiene(bWheelRayTracingEnabled, bShowCalipers, bRivalWheelLod1Active, bWheelShadowsEnabled); }
	void SetRivalWheelLod1ForTest(bool bEnableLod1) { ApplyWheelAndCaliperHygiene(bWheelRayTracingEnabled, bCalipersVisible, bEnableLod1, bWheelShadowsEnabled); }
	void SetWheelShadowsEnabledForTest(bool bEnableShadows) { ApplyWheelAndCaliperHygiene(bWheelRayTracingEnabled, bCalipersVisible, bRivalWheelLod1Active, bEnableShadows); }

	// Sentinel requesting the vehicle's configured static camber in SetWheelPose().
	static constexpr float UseStaticCamber = 1.e9f;

	// FL, FR, RL, RR. Positive steer turns right; positive spin rolls forward;
	// negative camber leans the wheel top inboard (UseStaticCamber uses vehicle static camber).
	void SetWheelPose(int32 Index, float SteerDegrees, float SpinDegrees, const FVector& LocalHub,
		float CamberDegrees = UseStaticCamber);
	void SetBrakeLights(bool bActive);
	// Smooth brake-light emissive intensity in [0, 1] (safe default 0).
	void SetBrakeIntensity(float Intensity);
	float GetBrakeIntensity() const { return FMath::Max(0.f, BrakeIntensity); }

	// Visuals 3.2B: Animated GT3 windshield wiper blade & cleared-arc wetness mask
	// (strictly rain-gated, 0 motion in Dry / Showroom / RenderStability; disabled on SU7 EV).
	static void ComputeWiperSweepState(
		float RainIntensity,
		float GlobalWetness,
		float WeatherTimeS,
		float PhaseOffsetS,
		bool bShowroomOrStability,
		const TourVehicleRegistry::FTourWiperSpec& Spec,
		float& OutAngleDeg,
		float& OutActive01);
	void UpdateWindshieldWiper(
		float RainIntensity,
		float GlobalWetness,
		float WeatherTimeS,
		int32 CarIndex,
		bool bShowroomOrStability);
	UProceduralMeshComponent* GetWindshieldWiperComponent() const { return WindshieldWiperMesh.Get(); }
	float GetAppliedWiperAngleDeg() const { return AppliedWiperAngleDeg; }
	float GetAppliedWiperActive01() const { return AppliedWiperActive01; }

	// 1:1 audio-synced GT3 exhaust backfire VFX & diffuser bounce light (strictly no-op on EV).
	void UpdateExhaustBackfire(const TourExhaustBackfire::FTourExhaustBackfireTelemetry& Telemetry,
		float DeltaSeconds, float DistanceToCameraCm = 0.0f, const FVector* CameraLocalPosCm = nullptr);
	void ResetExhaustBackfire();
	UTourExhaustBackfireComponent* GetExhaustBackfireComponent() const { return ExhaustBackfire.Get(); }

	// Pure helper: returns true only when swapping the shell GLASS slot to opaque DistantGlassMaterial
	// at >23 m will not occlude rear taillights/brake lights (split-package GT3 cars route rear lamps
	// into a dedicated BRAKELIGHT slot, whereas SU7 Ultra's Glass slot sits directly over Red/TailBrake).
	static bool ShouldSwapGlassForDistantTier(const TourVehicleRegistry::FVehicleEntry& Spec);

	// Item 484 Q2: Physical horizontal rear taillight URectLight geometry spec per vehicle
	// (completely replaces legacy -34 deg downward circular RearCrimsonBounceLight USpotLightComponent).
	struct FTourRearTaillightRectSpec
	{
		bool bDualBars = true;               // false = single full-width bar (SU7, 992); true = symmetric L/R bars
		FVector LocalOffsetCm = FVector(-220.0, 56.0, 30.0); // cm, chassis-local rear mount (+Y = half-spacing)
		FVector FiaRainLightLocalOffsetCm = FVector(-223.0, 0.0, -10.0); // cm, exact per-model GT3 diffuser FIA LED pod center
		float SourceWidthCm = 38.0f;         // cm, tightened horizontal emitting bar width (kills bottom-screen red carpet)
		float SourceHeightCm = 3.8f;         // cm, ultra-slim vertical height (3.5..6.5 cm)
		float PitchDeg = -2.4f;              // deg, low grazing rear pitch in [-6..0] deg (eliminates ground disc)
		float BarnDoorAngleDeg = 29.0f;      // deg, Route B-v3 cohesive ruby columns + wet diffuser spill
		float BarnDoorLengthCm = 34.0f;      // cm, virtual optical lens housing depth
		float AttenuationRadiusCm = 820.0f;  // cm (8.2 m), long stretched wet-road specular reflection columns
		float SpecularScale = 1.00f;         // full grazing specular highlight column on wet asphalt (UE clamps [0..1])
		float DiffuseScale = 0.018f;         // restrained wet diffuser spill without ground wash
	};

	// Named photometric constants for physical inverse-squared rear taillight RectLights (Candelas).
	// Visuals 3.0 Wave 1+2: Sourced from physical SI candelas in TourRadiometry for both Wet & Dry Dusk.
	static constexpr float RearRectBrakePeakCandelas = TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::RearBrakeRectPeakPhysicalCd);
	static constexpr float RearRectDryDuskBrakePeakCandelas = TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::RearBrakeRectDryDuskPhysicalCd);
	static constexpr float RearRectRainStrobePeakCandelas = TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::RearRainStrobePeakPhysicalCd);
	static constexpr float RearRectRivalRoleScale = 0.85f;         // dimensionless, rival car intensity scale
	static constexpr float RearRectDualBarSplit = 0.55f;           // dimensionless, per-bar share for dual-bar cars
	static constexpr float RearRectActiveThresholdCd = 0.02f;      // cd, visibility gate preventing idle ground wash
	static constexpr float RearRectVolumetricScatterPeak = 2.4f;   // volumetric mist scatter during heavy-rain braking
	// Performance 1.2 Wave 2 (P1.2-B2): Rival headlight halo MID dirty-check epsilon (zero magic numbers).
	static constexpr float HaloIntensityDirtyEps = 0.005f;         // dimensionless, skips redundant MID writes

	static FTourRearTaillightRectSpec ResolveRearTaillightRectSpec(ETourVehicleId Model);
	static float ComputeRearTaillightRectIntensityCandelas(
		float BrakeIntensity,
		float RainStrobePulse,
		bool bIsGT3,
		bool bIsFocusCar,
		bool bDualBars,
		bool bWetRoad = true);

	// Item 553 Option 2A + Visuals 3.0 Wave 1/2: Physical inverse-squared GT3 endurance low-beam headlights
	static constexpr float FocusHeadlightDipPitchDeg = -4.2f;       // deg, grounded road dip
	static constexpr float FocusHeadlightInnerConeDeg = 8.0f;       // deg, soft central beam core
	static constexpr float FocusHeadlightOuterConeDeg = 36.0f;      // deg, wide soft penumbra (zero sharp triangle edge)
	static constexpr float FocusHeadlightSourceRadiusCm = 10.0f;    // cm, compact LED projector lens
	static constexpr float FocusHeadlightDryRadiusCm = 3800.0f;     // cm (38 m), dry dusk low-beam reach
	static constexpr float FocusHeadlightWetRadiusCm = 5200.0f;     // cm (52 m), wet/rain penetration reach
	static constexpr float FocusHeadlightDryMinCandelas = TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::FocusHeadlightDryMinPhysicalCd);
	static constexpr float FocusHeadlightDryMaxCandelas = TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::FocusHeadlightDryMaxPhysicalCd);
	static constexpr float FocusHeadlightWetMinCandelas = TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::FocusHeadlightWetMinPhysicalCd);
	static constexpr float FocusHeadlightWetMaxCandelas = TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::FocusHeadlightWetMaxPhysicalCd);
	static constexpr float RivalHeadlightDryDuskCandelas = TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::RivalHeadlightDryDuskPhysicalCd);
	static constexpr float RivalHeadlightWetCandelas = TourRadiometry::PhysicalCandelasToEngine(TourRadiometry::RivalHeadlightWetPhysicalCd);
	static constexpr float RivalHeadlightRadiusCm = 2800.0f;        // cm (28 m), close-rival forward road pool
	static constexpr float FocusHeadlightWetSpecularScale = 0.90f;  // Route B-v3 crisp wet-tarmac LED beam reflections
	static constexpr float FocusHeadlightDrySpecularScale = 0.25f;  // subtle dry low-beam specular (Wave 2 reflection enabled)
	static constexpr float FocusHeadlightWetReflectThresh = 0.10f;  // [0..1], wet vs dry road threshold
	static constexpr float FocusHeadlightLeadCloseDistCm = 1000.0f; // cm (10 m), min close-following attenuation floor
	static constexpr float FocusHeadlightLeadFarDistCm = 2000.0f;   // cm (20 m), full unattenuated beam distance
	static constexpr float FocusHeadlightLeadMinAtten = 0.38f;      // Route B-v3 grazing-dip close-follow preserves tarmac beam without bumper washout

	// Wave 2A / Item 446 / Item 458 / Item 484 Q2 / Item 553 Option 2A / Visuals 3.0 Wave 2 weather lighting:
	void SetWeatherLightingState(
		int32 InCarIndex,
		bool bInIsFocusCar,
		float InRainLightActive,
		float InHeadlightBoost,
		bool bInShowroomSuppressed,
		float InLeadCarDistCm = -1.0f,
		float InCarSpeedMps = -1.0f,
		bool bInAllowRearCrimsonBounce = false,
		float InRearRedBounceDrive = 0.0f,
		bool bInEnableVolumetricHeadlights = false,
		float InBrakeDrive = -1.0f,
		float InRainStrobeDrive = -1.0f,
		bool bInUseExternalBatchedHalos = false,
		float InGlobalWetness = -1.0f,
		bool bInAllowRivalHeadlightSpot = false);

	int32 GetActiveHeadlightSpotCount() const;
	bool AreHeadlightHalosVisible() const;
	bool IsUsingExternalBatchedHalos() const { return bExternalBatchedHalosActive; }
	UTourVfxQuadMeshComponent* GetHeadlightHaloMeshComponent() const { return HeadlightHaloMesh.Get(); }
	uint64 GetHaloMidParamWriteCount() const { return HaloMidParamWriteCount; }
	bool IsRearCrimsonBounceActive() const;
	int32 GetRearTaillightRectLightCount() const;
	URectLightComponent* GetRearTaillightRectLight(int32 Index) const;
	float GetHeadlightVolumetricScatteringIntensity() const;
	float GetAppliedRainLightPhaseOffset() const { return AppliedRainLightPhaseOffset; }
	FVector GetHeadlightSpotRelativeLocation(int32 SideIndex) const;
	float GetHeadlightSpotOuterConeAngleDeg() const;
	bool DoesHeadlightSpotAffectReflection() const;
	bool DoesHeadlightSpotUseInverseSquaredFalloff() const;

	// ACES-safe SU7 Ultra coachwork taillight/brake-light linear RGB constants (behind 82.6%-opaque M_Glazing):
	// subtle blue counter-tint neutralizes ACES AP1 red-to-orange skew under +0.32 EV / Sun=11.4.
	static const FLinearColor Su7TailLightCrimsonColor;
	static const FLinearColor Su7TailBrakeUnlitColor;
	static const FLinearColor Su7TailBrakeLitColor;
	static const FLinearColor Su7TailLensReflectorColor;
	// Wheel angular speed in rad/s driving subtle radial motion sheen/roughness (safe default 0).
	// SetWheelSpinSpeed applies a uniform speed to all 4 corners (backward-compatible).
	// SetWheelSpinSpeeds / per-corner overload drives each wheel's own MID independently so
	// spinning rear burnout wheels blur while stationary/locked front wheels stay crisp.
	void SetWheelSpinSpeed(float RadiansPerSecond);
	void SetWheelSpinSpeeds(const float (&RadiansPerSecond)[4]);
	void SetWheelSpinSpeed(int32 Corner, float RadiansPerSecond);
	float GetWheelSpinSpeed(int32 Corner) const;

	// Visuals 2.2B Wave 2: Physical brake-disc thermal glow normalization & per-corner MID drive
	// (read-only consumption of physics BrakeDiscTempC[4], zero physics side effects).
	static constexpr float BrakeDiscGlowStartTempC = 380.0f; // degC, onset of visible dark-cherry incandescence
	static constexpr float BrakeDiscGlowSpanTempC  = 470.0f; // degC, 380..850 C -> [0..1]
	static constexpr float BrakeDiscTempDirtyEps   = 0.005f; // dimensionless, skips redundant MID writes
	static float ComputeBrakeDiscTempNorm(float TempC);
	void SetBrakeDiscTempC(int32 Corner, float TempC);
	void SetBrakeDiscTempsC(const float (&TempC)[4]);
	float GetBrakeDiscTempNorm(int32 Corner) const;

	// Visuals 3.0 Wave 3 + Perf 2.3 Wave 2.3A (Pillar 2.3-A2): Shared static-mesh rotating wheel-blur disc
	// inspection & Wave 4 progressive race-stint grime/brake dust (strictly 0.0 in Showroom & RenderStability).
	UStaticMeshComponent* GetWheelBlurDiscComponent(int32 Index) const { return (Index >= 0 && Index < 4) ? WheelBlurDiscs[Index].Get() : nullptr; }
	float GetWheelBlurAlpha(int32 Corner) const;
	void SetStintGrime01(float Grime);
	float GetStintGrime01() const { return StintGrime01; }
	void SetBrakeDust01(float Dust);
	float GetBrakeDust01() const { return BrakeDust01; }
	void ResetStintWear();
	// Visuals 3.1A: Diagnostic getters verifying live wet CarSpeedMps MID propagation.
	float GetAppliedWetMidCarSpeedMps() const { return AppliedWetMidCarSpeedMps; }
	uint64 GetCarSpeedMidParamWriteCount() const { return CarSpeedMidParamWriteCount; }
	// Main-menu / grid paint selection: applies full Wave B dual-path descriptor (RaceLivery,
	// Clean UV0 4-Channel PaintMask FactoryPaint/MinimalistStripe, clean OEM glass sunstrip,
	// or SU7 Ultra stripe-delete / custom stripe / curated caliper finish).
	void SetPaintVariant(const TourVehicleRegistry::FVehiclePaintDescriptor& Paint);
	// Backward-compatible legacy 5-parameter paint setter.
	void SetPaintVariant(const FLinearColor& Color, float Metallic, float Roughness, float Coat, float CoatRoughness);
	// Pin Showroom preview vehicles to lossless LOD0 (730k tris); track cars use multi-LOD (LOD1+ shell).
	void SetShowroomHeroLOD(bool bHero) { bShowroomHeroLOD = bHero; }

	// Distance-based LOD, ray-tracing proxy, and translucent glazing detail tier for multi-car races.
	// Player car, Showroom hero car, and close side-by-side/drafting rivals (< ~30-35 m) stay HeroClose.
	enum class ERivalDetailTier : uint8
	{
		HeroClose = 0,
		DistantMid = 1,
		DistantFar = 2,
	};
	// Pure helper (Wave 2A): when headlights are boosted in rain/wet/low-light, keep CloseGlassMaterial
	// (with HDR EmissiveTex headlights) active through DistantMid (35-65 m) so chasing headlights shine
	// in rain and inside M_Gt3Mirror; in dry clear daylight preserve the legacy >35 m opaque swap.
	static bool ShouldUseDistantOpaqueGlass(ERivalDetailTier Tier, bool bHeadlightsBoosted);
	static ERivalDetailTier ComputeDetailTier(double CameraDistanceCm, ERivalDetailTier CurrentTier, bool bForceHero);
	// Item 554: Scale raw camera distance by tan(HFov/2)/tan(75 deg/2) so narrow-FOV TV telephoto cameras
	// select LOD/glass tiers by apparent screen size while wide chase camera thresholds stay 1.0x unchanged.
	static double ComputeFovScaledDistanceCm(double RawDistCm, float CameraHorizontalFovDeg);
	// Item 554: Shell HWRT TLAS culling stays strictly gated on raw world distance (>65 m off, <58 m on).
	static bool ComputeShellRayTracingEnabled(double RawCameraDistanceCm, bool bCurrentEnabled, bool bForceHero);
	// Item 295 (T1.6): Hysteresis gates for rival wheel/caliper HWRT (>18 m off, <15 m on)
	// and distant brake caliper visibility (>30 m hidden, <26 m shown). Showroom hero stays true.
	static bool ComputeWheelRayTracingEnabled(double CameraDistanceCm, bool bCurrentEnabled, bool bForceHero);
	static bool ComputeCaliperVisible(double CameraDistanceCm, bool bCurrentVisible, bool bForceHero);
	// P1.1-C1: Hysteresis gate for non-focus rival wheel LOD1 (>15 m LOD1, <12 m auto LOD0).
	static bool ComputeRivalWheelLod1Active(double CameraDistanceCm, bool bCurrentLod1Active, bool bForceHero);
	// Wave 2.2B (B2): Hysteresis gate for non-focus rival wheel VSM shadows (>30 m off, <26 m on; focus/showroom always on).
	static bool ComputeWheelShadowEnabled(double CameraDistanceCm, bool bCurrentEnabled, bool bForceHero);
	// Perf 2.3 Wave 2.3A (Pillar 2.3-A2): Cull wheel blur discs beyond HeroClose (DistantMid 35 m enter / 30 m exit hysteresis).
	static bool ComputeWheelBlurDiscVisible(float BlurAlpha, ERivalDetailTier Tier, bool bShowroomHero);
	// Perf 2.3 Wave 2.3B (Pillar 2.3-B2): Skip redundant relative wheel pose & wheel MID RenderThread
	// writes on distant non-focus rivals (>65 m DistantFar, <8 px wheel height); flushed on tier return.
	static bool ShouldSkipDistantWheelPoseWrite(ERivalDetailTier Tier, bool bIsFocusCar, bool bShowroomHero);
	static bool ShouldSkipDistantWheelMidWrite(ERivalDetailTier Tier, bool bIsFocusCar, bool bShowroomHero);
	static int32 ResolveTrackWheelForcedLod(ERivalDetailTier Tier, bool bRivalLod1Active, int32 NumWheelLODs);
	// Attenuates moving M_ContactAO grounding decal on fast rivals beyond 15 m where VSM + Contact Shadows
	// already ground the car, eliminating trailing dark smudges on static-velocity asphalt.
	static float ComputeContactAOStrength(double CameraDistanceCm, double SpeedMps, bool bForceHero);
	UMaterialInstanceDynamic* GetContactAOMID() const { return ContactAOMID.Get(); }
	ERivalDetailTier GetDetailTier() const { return DetailTier; }
	void SetDetailTierForTest(ERivalDetailTier NewTier) { ApplyDetailTier(NewTier); }

protected:
	virtual void BeginPlay() override;
	virtual void Tick(float DeltaSeconds) override;

private:
	void ApplyDetailTier(ERivalDetailTier NewTier);
	void RefreshGlassSlotMaterial();
	void EnsureFocusHeadlightSpots();
	void EnsureRivalHeadlightSpot();
	void EnsureRearTaillightRectLights();
	void EnsureRivalHeadlightHalos();
	void EnsureHeadlightVolumetricCones();
	void EnsureRainLightWetHalos();
	void ApplyWheelAndCaliperHygiene(bool bEnableWheelRT, bool bShowCalipers, bool bEnableRivalWheelLod1, bool bEnableWheelShadows = true);
	void UpdateContactAOStrength(double CameraDistanceCm, float DeltaSeconds);
	void InitializeWheelBlurDiscs();
	void InitializeWindshieldWiper();
	void RefreshWheelBlurDiscVisibility(int32 Corner);
	void SyncWheelBlurDiscMidParams(int32 Corner);
	void FlushDeferredWheelVisualState();
	void UpdateWheelBlurDiscTransform(int32 Corner, const FVector& HubPos, const FQuat& CaliperRot);
	void UpdateStintWear(float DeltaSeconds);
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Shell;
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Wheels[4];
	UPROPERTY() TObjectPtr<UProceduralMeshComponent> Calipers[4];
	UPROPERTY() TObjectPtr<UStaticMeshComponent> WheelBlurDiscs[4];
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> WheelBlurDiscMIDs[4];
	float WheelBlurDiscOutboardYCm[4] = { 0.f, 0.f, 0.f, 0.f };
	FVector StaticShellLiftOffsetCm = FVector::ZeroVector;
	UPROPERTY() TObjectPtr<UStaticMeshComponent> StaticShell;
	UPROPERTY() TObjectPtr<UStaticMeshComponent> StaticShellShadowProxy;
	UPROPERTY() TObjectPtr<UStaticMeshComponent> StaticWheels[4];
	UPROPERTY() TObjectPtr<UStaticMeshComponent> StaticCalipers[4];
	UPROPERTY() TObjectPtr<UMaterialInterface> WindowMaterial;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> TailLights;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> TailBrakeLights;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> TailLensMaterial;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> Su7HeadlightMaterial;
	UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> WheelSpinMaterials;
	TArray<int32> WheelSpinMaterialCorners;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> PaintMaterial;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> GrilleMaskedMaterial;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> StripeMaterial;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> CaliperMaterial;
	UPROPERTY() TObjectPtr<UMaterialInterface> CloseGlassMaterial;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> CloseGlassMID;
	UPROPERTY() TObjectPtr<UMaterialInstanceDynamic> DistantGlassMaterial;
	UPROPERTY() TObjectPtr<UTexture> DefaultBodyBaseColorTex;
	UPROPERTY() TObjectPtr<UTexture> DefaultGlassBaseColorTex;
	UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> WindshieldWiperMesh;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> WindshieldWiperMID;
	UPROPERTY(Transient) TObjectPtr<UProceduralMeshComponent> OnboardCowlBaffleMesh;
	void InitializeOnboardCowlBaffle();
	bool bWiperGlassStaticParamsPushed = false;
	float AppliedWiperAngleDeg = -999.f;
	float AppliedWiperActive01 = -1.f;
	UPROPERTY(Transient) TObjectPtr<UTourExhaustBackfireComponent> ExhaustBackfire;
	UPROPERTY(Transient) TObjectPtr<USpotLightComponent> HeadlightSpotL;
	UPROPERTY(Transient) TObjectPtr<USpotLightComponent> HeadlightSpotR;
	UPROPERTY(Transient) TObjectPtr<USpotLightComponent> RivalHeadlightSpot;
	UPROPERTY(Transient) TObjectPtr<URectLightComponent> RearTaillightRectLightL;
	UPROPERTY(Transient) TObjectPtr<URectLightComponent> RearTaillightRectLightR;
	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> HeadlightHaloMesh;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> HeadlightHaloMID;
	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> HeadlightVolumetricConeMesh;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> HeadlightVolumetricConeMID;
	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> RainLightHaloMesh;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> RainLightHaloMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> Su7GlazingMaterial;
	TWeakObjectPtr<UMaterialInstanceDynamic> ContactAOMID;
	FVector PrevContactAOActorLoc = FVector::ZeroVector;
	bool bHasPrevContactAOLoc = false;
	bool bContactFootprintSynced = false;
	float LastContactAOStrength = -1.f;
	float AppliedCarSpeedMps = -2.f;
	float AppliedWetMidCarSpeedMps = -2.f;
	uint64 CarSpeedMidParamWriteCount = 0;
	int32 GlassSlotIndex = INDEX_NONE;
	ERivalDetailTier DetailTier = ERivalDetailTier::HeroClose;
	bool bShellRayTracingEnabled = true;
	bool bWheelRayTracingEnabled = true;
	bool bCalipersVisible = true;
	bool bRivalWheelLod1Active = false;
	bool bWheelShadowsEnabled = true;
	bool bLastReportedFocusCar = false;
	bool bHeadlightsBoostedForRain = false;
	bool bHeadlightHalosVisible = false;
	bool bExternalBatchedHalosActive = false;
	bool bHeadlightVolumetricConesVisible = false;
	float AppliedConeIntensity = -1.f;
	float AppliedConeLeadClipCm = -1.f;
	bool bRainLightHalosVisible = false;
	float AppliedRainHaloBrake = -1.f;
	float AppliedRainHaloStrobe = -1.f;
	float AppliedHaloIntensity = -1.f;
	uint64 HaloMidParamWriteCount = 0;
	float AppliedRainLightPhaseOffset = -1.f;
	float AppliedSu7HeadlightBoost = 1.f;
	bool bKestrel = false;
	const TourVehicleRegistry::FVehicleEntry* RequestedEntry = nullptr;
	const TourVehicleRegistry::FVehicleEntry* LoadedEntry = nullptr;
	bool bUsingStaticMeshes = false;
	bool bUsingTrackShadowProxies = false;
	bool bUsingDedicatedShadowProxyMesh = false;
	bool bShowroomHeroLOD = false;
	bool bBraking = false;
	float BrakeIntensity = -1.f;
	float WheelSpinSpeedRad[4] = {-1.f, -1.f, -1.f, -1.f};
	float WheelBlurAlpha[4] = {0.f, 0.f, 0.f, 0.f};
	float LastRawSpinDegrees[4] = {0.f, 0.f, 0.f, 0.f};
	float VisualSpinDegrees[4] = {0.f, 0.f, 0.f, 0.f};
	bool bHasVisualSpinState[4] = {false, false, false, false};
	float BrakeDiscTempNorm[4] = {-1.f, -1.f, -1.f, -1.f};
	float AppliedGlobalWetness = 0.f;
	float StintGrime01 = 0.f;
	float AppliedStintGrime01 = -1.f;
	float BrakeDust01 = 0.f;
	float AppliedBrakeDust01 = -1.f;
	FVector CachedWheelHubPos[4] = { FVector::ZeroVector, FVector::ZeroVector, FVector::ZeroVector, FVector::ZeroVector };
	FQuat CachedWheelRot[4] = { FQuat::Identity, FQuat::Identity, FQuat::Identity, FQuat::Identity };
	FQuat CachedCaliperRot[4] = { FQuat::Identity, FQuat::Identity, FQuat::Identity, FQuat::Identity };
	bool bHasCachedWheelPose[4] = { false, false, false, false };
	bool bWheelPoseDeferredInDistantFar = false;
	bool bWheelMidDeferredInDistantFar = false;
	uint64 SkippedHiddenCaliperPoseWrites = 0;
	uint64 SkippedDistantWheelPoseWrites = 0;
	uint64 SkippedHiddenOrDistantWheelMidWrites = 0;
};
