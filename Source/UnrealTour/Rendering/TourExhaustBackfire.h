#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "../TourAtmosphereTypes.h"
#include "../Vehicle/TourVehicleTypes.h"
#include "TourExhaustBackfire.generated.h"

class UMaterialInstanceDynamic;
class UPointLightComponent;
class UTourVfxQuadMeshComponent;

namespace TourExhaustBackfire
{
	// Named physical & optical motorsport calibration constants (units & rationale documented).
	namespace Constants
	{
		// Maximum exhaust pipe tips per vehicle (0 for EV, 1 for BMW M4 GT3 right-fender exit,
		// 2 for twin-pipe GT3 cars). Fixed capacity guarantees zero heap allocation.
		inline constexpr int32 MaxPipeTips = 2;

		// Real FIA GT3 unburned-fuel detonation flash duration envelope (s):
		// 50..150 ms total luminous lifetime, completely extinguished by <= 150 ms (strictly 0 by 160 ms).
		inline constexpr float MinFlashDurationS        = 0.050f; // s, shortest crisp high-RPM ignition-cut bang
		inline constexpr float MaxFlashDurationS        = 0.150f; // s, longest rich large-displacement overrun pop
		inline constexpr float GuaranteedExtinctAfterS  = 0.160f; // s, strict upper bound after which output == 0

		// Incandescent blue-white core lifetime (s):
		// Peak ~4500-6500 K ionized plasma flashes in the first 20-45 ms, decaying rapidly into a
		// tight ~1800-2400 K amber-orange unburned-fuel tail before complete extinction.
		inline constexpr float MinCoreDurationS         = 0.020f; // s, shortest NA core flash window
		inline constexpr float MaxCoreDurationS         = 0.045f; // s, longest high-energy core flash window
		inline constexpr float CoreRiseTimeS            = 0.006f; // s, violent detonation shock rise time

		// Exact 1:1 audio-sync edge thresholds matching TourAudioPowertrain.cpp & TourAudioRivals.cpp:
		// Guarantees zero frame desync between audio bang one-shots and visual backfire flashes.
		inline constexpr float AudioSyncCutEngageThresh   = 0.48f; // dimensionless, ShiftCut = 1 - Powertrain.ShiftCut
		inline constexpr float AudioSyncCutReleaseThresh  = 0.22f; // dimensionless, ignition re-light bang edge
		inline constexpr float AudioSyncBlipEngageThresh  = 0.35f; // dimensionless, downshift auto-blip rising edge
		inline constexpr float AudioSyncBlipReleaseThresh = 0.12f; // dimensionless, blip latch reset hysteresis
		inline constexpr float AudioSyncLiftPrevThrThresh = 0.50f; // dimensionless, pre-lift throttle load threshold
		inline constexpr float AudioSyncLiftCurThrThresh  = 0.15f; // dimensionless, post-lift closed-throttle threshold
		inline constexpr float AudioSyncOverrunThrMax     = 0.18f; // dimensionless, overrun pop max throttle gate
		inline constexpr float AudioSyncOverrunCutMax     = 0.25f; // dimensionless, suppress overrun pop during active cut

		// Strict physical RPM/load/thermal AND gates preventing cold, low-RPM, or part-throttle flames:
		inline constexpr float UpshiftMinRpmRatio           = 0.80f; // fraction of redline for WOT upshift ignition-cut flash
		inline constexpr float UpshiftMinThrottle           = 0.75f; // throttle fraction required for WOT upshift flash
		inline constexpr float UpshiftMinHeat               = 0.45f; // minimum ExhaustHeat [0..1] for upshift flash
		inline constexpr float DownshiftMinRpmRatio         = 0.56f; // fraction of redline for downshift auto-blip flash (0% in pit/low-speed)
		inline constexpr float DownshiftMinHeat             = 0.35f; // minimum ExhaustHeat [0..1] for downshift flash
		inline constexpr float LiftOffMinRpmRatio           = 0.65f; // fraction of redline for lift-off overrun flash
		inline constexpr float LiftOffMinHeat               = 0.50f; // minimum ExhaustHeat [0..1] for lift-off flash
		inline constexpr float OverrunMinRpmRatio           = 0.52f; // fraction of redline for coasting overrun pop
		inline constexpr float OverrunMinHeat               = 0.45f; // minimum ExhaustHeat [0..1] for coasting overrun pop

		// Exhaust manifold/tailpipe thermal accumulation constants (builds over ~2.5-3.5 s at WOT, cools smoothly on overrun):
		inline constexpr float ExhaustHeatBuildTauS         = 1.55f; // s, exponential warm-up time constant (~0.80 at 2.5 s, ~0.89 at 3.5 s)
		inline constexpr float ExhaustHeatCoolTauS          = 6.50f; // s, exponential cool-down time constant (stays hot across 1.2 s braking)
		inline constexpr float ExhaustHeatFullHot           = 0.85f; // ExhaustHeat at/above which full target probabilities apply
		inline constexpr float ExhaustHeatMinProbScale      = 0.65f; // smooth probability floor right at MinHeat threshold

		// Sustained rev-limiter cooldown relaxation (matches TourAudioPowertrain.cpp):
		inline constexpr float LimiterSustainedDelayS       = 0.40f; // s, sustained limiter hold before cooldown relaxation begins
		inline constexpr float LimiterSustainedRampS        = 0.80f; // s, ramp duration to full cooldown relaxation
		inline constexpr float LimiterSustainedCooldownScale= 1.85f; // max cooldown multiplier under sustained limiter

		// Optical radiance & tarmac/diffuser bounce light calibration (ACES Filmic, BloomThreshold=1.90):
		// Physically consistent linear radiance: restrained under bright Noon+Clear, vivid under Dusk+Overcast.
		inline constexpr float BounceLightAttenuationCm   = 290.0f; // cm (2.9 m), short-range diffuser & asphalt bounce
		inline constexpr float BounceLightSourceRadiusCm  = 11.0f;  // cm, soft flame-plume specular reflection radius
		inline constexpr float BounceLightCullDistCm      = 4000.0f;// cm (40 m), tighten rival bounce light to prevent 8-car T1 clearcoat strobe
		inline constexpr float FlameMeshCullDistCm        = 13000.0f;// cm (130 m), preserve distant rival flame draw

		// Monza 6->1 heavy-braking cascade & Dusk+Overcast bounce damping discipline:
		inline constexpr float RapidCascadeWindowS        = 0.160f; // s, consecutive triggers < 0.16 s apply dark-gap damping
		inline constexpr float RapidCascadeDarkGapS       = 0.020f; // s, minimum dark-gap blanking between overlapping rapid pops
		inline constexpr float RapidCascadeDurationScale  = 0.68f;  // duration damping factor during rapid < 0.16 s downshift cascades
		inline constexpr float RapidCascadeIntensityScale = 0.85f;  // amplitude damping factor during rapid < 0.16 s cascades
		inline constexpr float DuskOvercastBounceScale    = 0.85f;  // BounceLightPeakCandelas damping under high-exposure Dusk + Overcast

		// Blackbody-inspired linear RGB anchors (ACES AP1 safe, zero cartoon neon clipping):
		// Core: ~6000 K CH/C2 plasma blue-cyan (pushes incandescent blue-white at peak, crisp blue rim);
		// Mid: ~2800 K stoichiometric gold-amber; Tail: ~1900 K unburned hydrocarbon amber-orange.
		inline const FLinearColor CoreBlackbodyColor = FLinearColor(0.18f, 0.56f, 1.72f, 1.0f);
		inline const FLinearColor MidBlackbodyColor  = FLinearColor(1.12f, 0.54f, 0.12f, 1.0f);
		inline const FLinearColor TailBlackbodyColor = FLinearColor(1.18f, 0.24f, 0.012f, 1.0f);

		// Tarmac bounce light chromaticity endpoints (warm golden-amber diffuser & asphalt kiss;
		// never a bleached white spotlight under ACES Filmic!).
		inline const FLinearColor BouncePeakColor    = FLinearColor(1.00f, 0.58f, 0.22f, 1.0f); // hot golden-amber flash kiss
		inline const FLinearColor BounceTailColor    = FLinearColor(1.00f, 0.30f, 0.04f, 1.0f); // deep warm amber diffuser glow

		inline constexpr const TCHAR* BackfireMaterialPath = TEXT("/Game/Surface/M_ExhaustBackfire.M_ExhaustBackfire");
		// Visuals 3.2B: Combustion GT3 exhaust heat-haze distortion card material & culling constants (0 MB RT pool).
		inline constexpr const TCHAR* HeatHazeMaterialPath = TEXT("/Game/Surface/M_ExhaustHeatHaze.M_ExhaustHeatHaze");
		inline constexpr float HeatHazeCullDistCm          = 3500.0f; // cm (35 m), hides sub-pixel distortion on distant rivals
		inline constexpr float HeatHazeDirtyEps            = 0.015f;  // dimensionless, skips redundant MID writes
	}

	// Visuals 3.2B: Pure RPM/speed/thermal gated combustion exhaust heat-haze intensity solver
	// (strictly 0.0 on SU7 EV, Showroom, and -TourStability / -TourSequence).
	UNREALTOUR_API float ComputeHeatHazeStrength(
		float RpmRatio,
		float VehicleSpeedMps,
		float ExhaustHeat01,
		bool bHasCombustionExhaust,
		bool bShowroomOrStability);

	enum class ETriggerKind : uint8
	{
		None               = 0,
		DownshiftAutoBlip  = 1, // Downshift auto-blip overrun fuel detonation (signature GT3 bang)
		UpshiftIgnitionCut = 2, // High-RPM flat-shift ignition-cut re-light crack
		LiftOffOverrunPop  = 3, // High-RPM throttle lift-off / deceleration overrun pop
		LimiterCutPop      = 4, // Hard ECU rev-limiter fuel/ignition cut pop
	};

	enum class EAspirationKind : uint8
	{
		Electric            = 0, // Zero combustion exhaust (Xiaomi SU7 Ultra)
		NaturallyAspirated  = 1, // Crisp, fast, high-velocity exhaust pressure pulse (Huracan V10, 992 Flat-6, AMG V8)
		TwinTurbocharged    = 2, // High-pressure anti-lag boost detonation with dense core (BMW M4 I6, McLaren 720S V8)
	};

	// Exact per-pipe physical exit anchor in ATourCarBody local space (UE cm, +X fwd, +Y right, +Z up).
	// Every coordinate is verified directly against the imported UE5 SM_*_Shell StaticMesh vertices.
	struct FTourExhaustPipeTip
	{
		FVector LocalOffsetCm   = FVector::ZeroVector;   // cm, pipe mouth center in ATourCarBody local frame
		FVector ExitDirection   = FVector(-1., 0., 0.);  // unit vector, physical exhaust gas exit direction
		float BoreRadiusCm      = 4.0f;                  // cm, inner exhaust pipe mouth radius
		float MaxJetLengthCm    = 38.0f;                 // cm, maximum supersonic flash lance reach
		float MaxJetRadiusCm    = 7.2f;                  // cm, half-width of crossed axial flame fin envelope
		float PhaseSeed         = 0.0f;                  // [0..1] per-tip organic turbulence offset
	};

	// Authoritative per-vehicle exhaust backfire geometry & thermodynamic profile.
	struct FTourExhaustBackfireSpec
	{
		ETourVehicleId VehicleId            = ETourVehicleId::Su7Ultra;
		bool bHasCombustionExhaust          = false; // Strictly false on Xiaomi SU7 Ultra EV!
		EAspirationKind Aspiration          = EAspirationKind::Electric;
		int32 TipCount                      = 0;
		FTourExhaustPipeTip Tips[Constants::MaxPipeTips];

		// Pooled dynamic bounce light anchor (ATourCarBody local cm).
		// For bilateral side-exit cars (AMG GT3 Evo), bLightMirrorCameraSide flips Y toward the camera.
		FVector BounceLightOffsetCm         = FVector::ZeroVector;
		bool bLightMirrorCameraSide         = false;

		// Physically grounded per-engine detonation timing (seconds, strictly within 50..150 ms).
		float UpshiftDurationS              = 0.072f; // s, high-RPM ignition-cut bang duration
		float DownshiftDurationS            = 0.115f; // s, downshift auto-blip overrun flash duration
		float OverrunDurationS              = 0.090f; // s, lift-off / coast overrun pop duration
		float LimiterDurationS              = 0.068f; // s, hard rev-limiter pop duration
		float CoreDurationFrac              = 0.34f;  // fraction of total flash spent in blue-white core (clamped to 20..45 ms)

		// Physically calibrated optical radiance & tarmac bounce intensity (Candelas).
		float CorePeakRadiance              = 14.0f;  // linear HDR radiance for blue-white plasma core
		float TailPeakRadiance              = 5.2f;   // linear HDR radiance for amber-orange outer/trailing flame
		float BounceLightPeakCandelas       = 4.8f;   // cd, crisp subtle rear diffuser & asphalt bounce at peak

		// Realistic FIA GT3 hot full-load flame probabilities (NA > Turbo) & audio-aligned limiter cadence.
		float UpshiftFireProb               = 0.0f;   // hot WOT high-RPM upshift ignition-cut flame probability
		float DownshiftFireProb             = 0.0f;   // hot high-RPM downshift auto-blip flame probability
		float LiftOffFireProb               = 0.0f;   // hot high-RPM abrupt throttle lift-off flame probability
		float OverrunPopProbScale           = 0.0f;   // visual coasting overrun flame scale (subset of audio pops)
		float LimiterPopRate                = 0.0f;   // matches FEngineAudioProfile::LimiterPopRate (TourAudioDsp.h)
		float LimiterPopCooldownS           = 0.060f; // s, matches FEngineAudioProfile::LimiterPopCooldownSec
		float MinRetriggerCooldownS         = 0.045f; // s, prevents double-triggering on noisy 1-frame jitter
		float SecondaryOverrunChance        = 0.0f;   // probability of crisp secondary crackle after standalone hot downshift
	};

	// Per-frame read-only powertrain/audio-bridge telemetry fed from ATourDriver (Player & AI).
	struct FTourExhaustBackfireTelemetry
	{
		float Rpm               = 0.0f;
		float RedlineRpm        = 8600.0f;
		float Throttle          = 0.0f;  // [0..1] driver/AI throttle pedal
		int32 Gear              = 0;     // 0=N, 1..6 forward
		float PhysicsShiftCut   = 0.0f;  // [0..1], matches Sound.PhysicsShiftCut = 1 - Powertrain.ShiftCut
		float PhysicsBlip       = 0.0f;  // [0..1], matches Sound.PhysicsBlip = Powertrain.ShiftBlip
		float TurboBoostNorm    = 0.0f;  // [0..1], live turbo boost pressure (0 on NA/EV)
		float VehicleSpeedMps   = 0.0f;  // m/s, live road speed (shears exhaust heat haze at high speed)
		bool bPhysicsGearbox    = false; // true on GT3 sequential ICE, false on EV
		bool bPhysicsLimiter    = false; // true when hard ECU rev-limiter is cutting
		bool bAllowOverrunPops  = true;  // true on track, false on standing-start grid hold
	};

	// Deterministic evaluated optical state for the current simulation frame.
	struct FTourExhaustBackfireEval
	{
		bool bActive                = false;
		ETriggerKind ActiveKind     = ETriggerKind::None;
		float AgeS                  = 0.0f;
		float DurationS             = 0.0f;
		float NormalizedAge         = 1.0f;  // [0..1]
		float HeatPhase             = 0.0f;  // [1..0]: 1 = hot blue-white core, 0 = cooling amber tail
		float CoreRadiance          = 0.0f;  // linear HDR core emission (0 when idle or past core window)
		float TailRadiance          = 0.0f;  // linear HDR amber tail emission (0 when idle or extinguished)
		float ActiveLengthNorm      = 0.0f;  // [0..1] axial jet reach fraction
		float BounceLightCandelas   = 0.0f;  // cd, strictly 0 when idle
		FLinearColor ApparentColor  = FLinearColor::Black; // effective blended flash chromaticity (blue-white -> amber)
		FLinearColor BounceColor    = FLinearColor::Black; // dynamic tarmac bounce light tint
		float SeedPhase             = 0.0f;
		uint32 TriggerCount         = 0;
		// Wave 0 shared audio-sync backfire event contract (strictly monotonic ID; valid even during rapid-cascade dark-gap blanking).
		uint32 BackfireEventId      = 0;
		ETriggerKind EventTriggerKind = ETriggerKind::None;
		float EventIntensity        = 0.0f;
	};

	// Authoritative lookup for all 6 UnrealTour vehicles (5 GT3 + Xiaomi SU7 Ultra EV).
	UNREALTOUR_API const FTourExhaustBackfireSpec& GetVehicleSpec(ETourVehicleId VehicleId);
	UNREALTOUR_API bool HasCombustionExhaust(ETourVehicleId VehicleId);
	// Atmosphere-aware bounce light damping (0.85x under Dusk + Overcast to prevent asphalt blowout / flash ducking).
	UNREALTOUR_API float ResolveBounceLightAtmosphereScale(const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos);
	// Visuals 3.1B: Decouples wet-road backfire diffuse wash damping from crisp wet specular asphalt reflection flash (+0.00 ms).
	UNREALTOUR_API void ResolveBounceLightWetResponse(
		const TourAtmosphere::FTourResolvedAtmosphere& ResolvedAtmos,
		float& OutDiffuseScale,
		float& OutSpecularScale,
		float& OutSourceRadiusCm);

	// Pure, zero-allocation deterministic state machine & thermodynamic decay evaluator.
	// Shared identically by live gameplay (Player + AI) and automated unit tests.
	struct UNREALTOUR_API FTourExhaustBackfireController
	{
	public:
		void Configure(ETourVehicleId VehicleId, uint32 DeterministicSeed = 1337u);
		void Reset();

		// Same-frame 1:1 telemetry step: detects exact audio-synced upshift cut, downshift blip,
		// lift-off overrun, and limiter pops, and advances the active detonation envelope.
		FTourExhaustBackfireEval Step(const FTourExhaustBackfireTelemetry& Telemetry, float DeltaSeconds);

		// Explicit deterministic trigger (used by unit tests, visual capture hooks, and direct event hooks).
		bool Trigger(ETriggerKind Kind, float IntensityScale = 1.0f, bool bApplyCascadeDamping = false);

		// Preheats exhaust thermal state [0..1] for deterministic tests / warm-start captures (strictly 0 on EV).
		void PreheatExhaust(float Heat01 = 0.95f);

		// Pure envelope evaluation at an arbitrary elapsed age (useful for tests & deterministic capture).
		FTourExhaustBackfireEval EvaluateCurrent() const;
		static FTourExhaustBackfireEval EvaluateAtAge(
			const FTourExhaustBackfireSpec& Spec,
			ETriggerKind Kind,
			float AgeS,
			float DurationS,
			float IntensityScale,
			float SeedPhase,
			uint32 TriggerCount);

		const FTourExhaustBackfireSpec& GetSpec() const { return Spec; }
		bool IsActive() const { return bFlashActive && FlashAgeS >= 0.0f; }
		float GetExhaustHeat() const { return ExhaustHeat; }
		uint32 GetTriggerCount() const { return TriggerCounter; }
		uint32 GetBackfireEventId() const { return TriggerCounter; }
		ETriggerKind GetLastTriggerKind() const { return LastTriggerKind; }
		float GetLastTriggerIntensity() const { return LastTriggerIntensity; }

	private:
		bool TriggerInternal(ETriggerKind Kind, float IntensityScale, bool bApplyRapidCascadeDamping);
		float ComputeHeatProbScale(float MinHeat) const;
		float NextRand01();
		float ResolveDurationForKind(ETriggerKind Kind, float IntensityScale) const;

		FTourExhaustBackfireSpec Spec;
		bool bConfigured             = false;

		// Active flash state.
		bool bFlashActive            = false;
		ETriggerKind ActiveKind      = ETriggerKind::None;
		ETriggerKind LastTriggerKind = ETriggerKind::None;
		float FlashAgeS              = 0.0f;
		float FlashDurationS         = 0.0f;
		float FlashIntensity         = 0.0f;
		float LastTriggerIntensity   = 0.0f;
		float ActiveSeedPhase        = 0.0f;
		uint32 TriggerCounter        = 0;

		// 1:1 Audio-sync edge detectors (identical state semantics to TourAudioPowertrain / TourAudioRivals).
		bool bCutEngaged             = false;
		bool bBlipEngaged            = false;
		float PrevThrottle           = 0.0f;
		float LiftDecay              = 0.0f;
		float OverrunSmooth          = 0.0f;
		float ExhaustHeat            = 0.0f; // [0..1] manifold/tailpipe thermal state
		float LimiterHoldS           = 0.0f; // s, sustained limiter hold timer
		float PopCooldownS           = 0.0f;
		float LimiterCooldownS       = 0.0f;
		float RetriggerCooldownS     = 0.0f;
		float TimeSinceLastTriggerS  = 10.0f;
		float TimeSinceLastExtinguishS = 10.0f;
		float PendingSecondaryDelayS = -1.0f;
		float PendingSecondaryScale  = 0.0f;
		uint32 RngState              = 0x9E3779B9u;
	};
}

/**
 * Zero-allocation per-car pooled exhaust backfire VFX + tarmac bounce light component.
 * Instantiated on ATourCarBody ONLY for combustion GT3 vehicles (strictly NOT created on SU7 Ultra EV).
 * Pre-allocates 1 lightweight UProceduralMeshComponent (all tips batched into 1 draw call),
 * 1 UMaterialInstanceDynamic, and 1 pooled UPointLightComponent at BeginPlay; zero per-pop allocations
 * and zero render/light cost when idle.
 */
UCLASS(NotBlueprintable, Transient)
class UNREALTOUR_API UTourExhaustBackfireComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UTourExhaustBackfireComponent();

	// Pre-allocates pooled flame geometry, MID, and 1 bounce point light for a combustion vehicle.
	// Strictly no-ops and creates zero child components if VehicleId has bHasCombustionExhaust == false.
	void InitializeForVehicle(ETourVehicleId VehicleId, uint32 DeterministicSeed = 1337u);

	// 1:1 same-frame telemetry step from ATourDriver (Player & AI).
	void UpdateTelemetry(const TourExhaustBackfire::FTourExhaustBackfireTelemetry& Telemetry, float DeltaSeconds,
		float DistanceToCameraCm = 0.0f, const FVector* CameraLocalPosCm = nullptr);

	// Explicit trigger, thermal preheat & immediate freeze/advance helpers (tests & deterministic offscreen proofs).
	bool TriggerBackfire(TourExhaustBackfire::ETriggerKind Kind, float IntensityScale = 1.0f);
	void PreheatExhaust(float Heat01 = 0.95f) { Controller.PreheatExhaust(Heat01); }
	void AdvanceFrozenEvaluation(float AgeSeconds, TourExhaustBackfire::ETriggerKind Kind, float IntensityScale = 1.0f,
		const FVector* CameraLocalPosCm = nullptr);

	// Immediate clean reset (car recovery, grid reset, restart, menu transition).
	void ResetBackfire();

	// Diagnostics & test accessors.
	bool IsInitialized() const { return bInitialized; }
	bool IsFlashVisible() const { return bCurrentlyVisible; }
	float GetExhaustHeat() const { return Controller.GetExhaustHeat(); }
	uint32 GetBackfireEventId() const { return Controller.GetBackfireEventId(); }
	TourExhaustBackfire::ETriggerKind GetLastBackfireTriggerKind() const { return Controller.GetLastTriggerKind(); }
	float GetLastBackfireIntensity() const { return Controller.GetLastTriggerIntensity(); }
	const TourExhaustBackfire::FTourExhaustBackfireSpec& GetSpec() const { return Controller.GetSpec(); }
	const TourExhaustBackfire::FTourExhaustBackfireEval& GetLastEval() const { return LastEval; }
	UTourVfxQuadMeshComponent* GetFlameMeshComponent() const { return FlameMesh.Get(); }
	UMaterialInstanceDynamic* GetFlameMID() const { return FlameMID.Get(); }
	UTourVfxQuadMeshComponent* GetHeatHazeMeshComponent() const { return HeatHazeMesh.Get(); }
	UMaterialInstanceDynamic* GetHeatHazeMID() const { return HeatHazeMID.Get(); }
	bool IsHeatHazeVisible() const { return bHeatHazeVisible; }
	float GetAppliedHeatHazeStrength() const { return AppliedHeatHazeStrength; }
	UPointLightComponent* GetBounceLightComponent() const { return BounceLight.Get(); }

private:
	void BuildPooledFlameMesh(const TourExhaustBackfire::FTourExhaustBackfireSpec& Spec);
	void BuildPooledHeatHazeMesh(const TourExhaustBackfire::FTourExhaustBackfireSpec& Spec);
	void UpdateHeatHaze(const TourExhaustBackfire::FTourExhaustBackfireTelemetry& Telemetry, float DeltaSeconds, float DistanceToCameraCm);
	void ApplyEvalToComponents(const TourExhaustBackfire::FTourExhaustBackfireEval& Eval,
		float DistanceToCameraCm, const FVector* CameraLocalPosCm);
	void SetIdleHidden();

	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> FlameMesh;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> FlameMID;
	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> HeatHazeMesh;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> HeatHazeMID;
	UPROPERTY(Transient) TObjectPtr<UPointLightComponent> BounceLight;

	TourExhaustBackfire::FTourExhaustBackfireController Controller;
	TourExhaustBackfire::FTourExhaustBackfireEval LastEval;
	bool bInitialized = false;
	bool bCurrentlyVisible = false;
	bool bLightCurrentlyVisible = false;
	bool bHeatHazeVisible = false;
	bool bHeatHazeDisabledByStability = false;
	float HeatHazePhase = 0.0f;
	float AppliedHeatHazeStrength = -1.0f;
	float LastAppliedLightSideSign = 1.0f;
};
