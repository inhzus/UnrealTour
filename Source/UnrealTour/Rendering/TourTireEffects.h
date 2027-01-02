#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Subsystems/WorldSubsystem.h"
#include "../TourSettings.h"
#include "../Vehicle/Physics/TourWheelSlipTelemetry.h"
#include "TourTireEffects.generated.h"

class UTourVfxQuadMeshComponent;
class UMaterialInstanceDynamic;
class UMaterialInterface;
class UNiagaraComponent;
class UNiagaraSystem;
class ATourDriver;

namespace TourTireEffects
{
	// Canonical VFX pool capacities, LOD thresholds, and surface offsets (RFC Item 198 Section 3).
	namespace Constants
	{
		// Skidmark ring buffer: 4,096 quads organized into 8 logical 512-quad dirty-tracked chunks,
		// submitted across at most 2 GPU mesh sections (2,048 quads / section -> <= 2 draw calls total).
		inline constexpr int32 MaxTrackedCars        = 8;
		inline constexpr int32 WheelsPerCar          = 4;
		inline constexpr int32 SkidNumChunks         = 8;
		inline constexpr int32 SkidQuadsPerChunk     = 512;
		inline constexpr int32 MaxSkidQuads          = SkidNumChunks * SkidQuadsPerChunk; // 4,096
		inline constexpr int32 SkidNumGpuSections    = 2;
		inline constexpr int32 SkidChunksPerSection  = SkidNumChunks / SkidNumGpuSections; // 4
		inline constexpr int32 SkidQuadsPerSection   = MaxSkidQuads / SkidNumGpuSections;  // 2,048
		inline constexpr int32 SkidFadeQuads         = 410; // Oldest 10% smoothly faded in-shader via UV1.x

		// Pooled single-draw-call smoke & dust billboard capacity.
		inline constexpr int32 MaxSmokePuffs         = 384;
		inline constexpr int32 FocusCarPuffBudget    = 160;
		inline constexpr int32 RivalPerCarPuffBudget = 32;

		// Item 458 M3: High-Density 3-Layer ACC-Intense wet spray & diffuser twin-vortex capacity
		// (Epic 1.0x = 2048, High 0.75x = 1536, Med 0.50x = 1024, Low 0.25x = 512; 1 DC zero-RT mesh).
		inline constexpr int32 MaxWetSprayPuffs           = 2048;
		inline constexpr int32 FocusCarWetSprayBudget     = 448;
		inline constexpr int32 RivalPerCarWetSprayBudget  = 256;
		inline constexpr float WetSprayBaseCullDistCm     = 8500.f;  // 85 m @ 75 deg -> 160 m @ <= 37.5 deg TV telephoto
		inline constexpr float WetSprayMaxCullDistCm      = 16000.f; // 160 m hard ceiling
		inline constexpr float WetSprayMinSpeedMps        = 10.0f;   // m/s (~36 km/h) minimum speed for aerodynamic spray lift
		inline constexpr float WetSprayMinWetness         = 0.12f;   // minimum effective wetness after dry-line suppression
		inline constexpr float WetSprayFocusPeakAlphaCap  = 0.24f;   // Contender A: restrained focus self-spray (eliminates pink chase fog)
		inline constexpr float WetSprayRivalPeakAlphaCap  = 0.44f;   // Contender A: dense brooding rival occlusion wall in HeavyRain pack
		inline constexpr float WetSprayMaxSpawnRateHz     = 34.0f;   // high-density multi-layer emission rate
		inline constexpr float WetSprayMinCooldownS       = 0.016f;
		inline constexpr float WetSprayMinSpacingCm       = 44.0f;
		inline constexpr float WetSprayWakeDragTauS       = 0.72f;
		inline constexpr float WetSprayMaxScreenRadRatio  = 0.19f;   // P1.3-A3: tightened 0.30 -> 0.19 to curb 10-25x fullscreen overdraw while keeping close-follow wake immersion

		// P1.3-A3: Frustum 45 m forward-pack density quota (preserves 100% spray on focus car + nearest 2 rivals).
		inline constexpr float WetSprayFrustumAheadDistCm      = 4500.f;  // 45 m forward-cone density quota reach
		inline constexpr float WetSprayFrustumMinAheadDot      = 0.25f;   // forward frustum half-cone cosine (~75 deg)
		inline constexpr float WetSprayBackCullDistCm          = 600.f;   // 6 m grace radius behind camera before skipping rival emission
		inline constexpr float WetSprayBackCullMaxDot          = -0.15f;  // strictly behind camera threshold
		inline constexpr int32 WetSprayDensityQuotaMinCars     = 4;       // >= 4 forward rivals activates adaptive pack quota
		inline constexpr int32 WetSprayFullBudgetNearestRivals = 2;       // nearest 1-2 forward rivals keep 100% full volume
		inline constexpr int32 WetSprayCongestedActivePoolCap  = 1050;    // congested-pack active pool ceiling (~950-1100 quads)

		// Rival distance LOD culling & following-visibility attenuation (cm).
		inline constexpr float RivalMidLodDistCm         = 2500.f; // 25 m: coarser skid step
		inline constexpr float RivalCullDistCm           = 6000.f; // 60 m: hard 0-puff & 0-skid cull
		inline constexpr float RivalPeakAlphaScale       = 0.65f;  // Item 237: attenuate rival smoke ahead of player sightline
		inline constexpr float RivalMaxRubberEndRadiusCm = 85.f;   // Item 237: cap rival rubber puff expansion
		inline constexpr float RivalMaxGravelEndRadiusCm = 120.f;  // Item 237: cap rival gravel dust expansion

		// Skidmark ribbon geometry & continuity rules (cm / s).
		inline constexpr float AsphaltNormalOffsetCm = 1.2f;   // Cleanly above CircuitWeathering static +0.34 cm decals
		inline constexpr float KerbNormalOffsetCm    = 1.5f;   // Cleanly above CircuitWeathering static +0.92 cm kerb scuffs
		inline constexpr float KerbFractionThreshold = 0.15f;
		inline constexpr float NormalStepDistCm      = 22.0f;  // 0.22 m standard ribbon quad length
		inline constexpr float TightStepDistCm       = 14.0f;  // 0.14 m smooth drift/burnout arc step
		inline constexpr float RivalStepDistCm       = 35.0f;  // 0.35 m mid-distance rival step
		inline constexpr float TeleportBreakDistCm   = 250.0f; // 2.5 m jump cleanly breaks ribbon continuity
		inline constexpr float MaxRibbonTimeGapS     = 0.35f;
		inline constexpr float MinRibbonNormalDot    = 0.50f;
		inline constexpr float SkidActivateThresh    = 0.05f;
		inline constexpr float SkidDeactivateThresh  = 0.03f;
		inline constexpr float StandstillPadHalfCm   = 16.0f;  // Stationary burnout contact patch half-length
		inline constexpr float StandstillPadPeriodS  = 0.22f;
		inline constexpr float DriftWidthBoostFactor = 0.35f;  // EffectiveWidth = BaseWidth * (1 + 0.35 * sin(|alpha|))
		inline constexpr float DirtCarryDecayDistCm  = 1800.f; // 18 m tarmac roll-off for dragged gravel/grass marks

		// Smoke / dust emission & fill-rate guards (cm / s) — Option B (GT7 / Forza Balanced).
		inline constexpr float SmokeActivateThresh   = 0.06f;
		inline constexpr float DriftSmokeOnset       = 0.52f;  // Strictly > mild/moderate cornering (0.25..0.45) -> 0 white smoke on mild slides
		inline constexpr float BurnoutSmokeOnset     = 0.38f;  // Real wheelspin onset before thermal accumulation
		inline constexpr float LockupSmokeOnset      = 0.45f;  // Braking lockup instant hot-patch puff threshold
		inline constexpr float LockupDebounceS       = 0.025f; // 25 ms micro-debounce (< 0.15 s crisp lockup response)
		inline constexpr float VfxHeatSmokeOnset     = 0.42f;  // Per-wheel VFX thermal threshold (~0.4-0.7 s drift, ~0.3-0.5 s burnout)
		inline constexpr float VfxHeatPowerOnsetW    = 8000.f; // W, slip power thermal onset (SU7 / GT3 / 992 parity)
		inline constexpr float VfxHeatPowerFullW     = 45000.f;// W, full slip power thermal drive
		inline constexpr float VfxHeatVelOnsetMps    = 2.5f;   // m/s, slip velocity thermal onset
		inline constexpr float VfxHeatVelFullMps     = 14.0f;  // m/s, full slip velocity thermal drive
		inline constexpr float MaxRubberPeakAlpha    = 0.38f;  // Smooth 0.00 -> 0.08 -> 0.38 cap (eliminates 0.32 opaque cliff)
		inline constexpr float MaxPuffCompositeAlpha = 0.42f;  // Hard translucent composite ceiling
		inline constexpr float DustActivateThresh    = 0.05f;
		inline constexpr float SprayActivateThresh   = 0.08f;
		inline constexpr float MinPuffCooldownS      = 0.028f; // >= 28 ms separation per wheel
		inline constexpr float MinPuffSpacingCm      = 55.0f;  // >= 0.55 m spacing when moving at speed
		inline constexpr float MaxRubberSpawnRateHz  = 24.0f;
		inline constexpr float MaxGravelSpawnRateHz  = 22.0f;
		inline constexpr float MaxGrassSpawnRateHz   = 10.0f;
		inline constexpr float MaxWetSprayRateHz     = 16.0f;
		inline constexpr float PuffWakeDragTauS      = 0.65f;
		inline constexpr float MaxScreenRadiusRatio  = 0.22f;  // Caps billboard diameter <= ~26% viewport height at 4K

		inline constexpr const TCHAR* SkidmarkMaterialPath       = TEXT("/Game/Surface/M_DynamicSkidmark.M_DynamicSkidmark");
		inline constexpr const TCHAR* SmokeMaterialPath          = TEXT("/Game/Surface/M_TireSmokePlume.M_TireSmokePlume");
		inline constexpr const TCHAR* WetSprayMaterialPath       = TEXT("/Game/Rendering/M_TireWetSpray.M_TireWetSpray");
		inline constexpr const TCHAR* WetSprayNoiseLutPath       = TEXT("/Game/Rendering/T_TireWetSpray_NoiseLUT.T_TireWetSpray_NoiseLUT");
		inline constexpr const TCHAR* SprayDropletNiagaraPath    = TEXT("/Game/UnrealTour/VFX/NS_TourSprayDropletsGPU.NS_TourSprayDropletsGPU");
		inline constexpr const TCHAR* UndertraySparksMaterialPath= TEXT("/Game/Surface/M_UndertraySparks.M_UndertraySparks");
		inline constexpr int32 MaxSprayRearLampCars              = 4; // 4 nearest active cars for live 3D analytical ruby scatter & GPU droplets

		// Visuals 3.1B: Physically gated dry-tarmac FIA GT3 titanium undertray bottoming sparks (1 DC when active, 0 when idle).
		inline constexpr int32 MaxSparkStreaks         = 128;
		inline constexpr float SparkMinSpeedMps        = 35.0f;   // m/s (126 km/h) high-speed kinetic floor (0 in pits/grid/hairpins)
		inline constexpr float SparkFullSpeedMps       = 65.0f;   // m/s (234 km/h) full kinetic spark energy
		inline constexpr float SparkMaxGlobalWetness   = 0.15f;   // strictly dry tarmac/kerb only (0 in rain/wet)
		inline constexpr float SparkFloorForceOnsetN   = 150.0f;  // N, direct 960 Hz Chaos underbody floor contact force onset
		inline constexpr float SparkFloorForceFullN    = 2500.0f; // N, full skid-block contact force
		inline constexpr float SparkBumpStopOnsetN     = 1800.0f; // N, high-energy physical bump-stop packer compression onset
		inline constexpr float SparkBumpStopFullN      = 9000.0f; // N, full bump-stop packer load
		inline constexpr float SparkMinTravelM         = 0.044f;  // m, strictly above GT3 BumpStopStartM (0.040..0.042 m)
		inline constexpr float SparkCullDistCm         = 11000.f; // cm (110 m)
		inline constexpr float SparkMaxSpawnRateHz     = 110.0f;  // sparse authentic titanium spark streaks/sec at full bottoming
	}

	enum class EPuffKind : uint8
	{
		None        = 0,
		RubberSmoke = 1,
		GravelDust  = 2,
		GrassMist   = 3,
		WetSpray    = 4,
	};

	// Item 458 M3: 3-Layer multi-scale wet tire & diffuser aerodynamic spray morphology.
	enum class EWetSprayLayer : uint8
	{
		ContactSplash  = 0, // Low tire contact-patch discrete high-speed water splash jet
		RoosterTail    = 1, // Wheel-arch dense trailing rooster-tail plume
		DiffuserVortex = 2, // Rear diffuser counter-rotating twin-vortex wake cloud (ACC-Intense)
	};

	struct FQualityBudget
	{
		int32 MaxSkidQuads     = Constants::MaxSkidQuads;
		int32 MaxSmokePuffs    = Constants::MaxSmokePuffs;
		int32 MaxWetSprayPuffs = Constants::MaxWetSprayPuffs;
	};

	// P1.3-A3: Per-car overdraw-aware density quota in congested 45 m forward packs.
	struct FWetSprayPackQuota
	{
		float SpawnRateScale    = 1.0f; // 1.0 for focus car & nearest 1-2 forward rivals
		float VortexRadiusScale = 1.0f; // DiffuserVortex EndRadius scale (1.0 for focus & nearest 1-2)
		int32 EffectivePoolCap  = Constants::MaxWetSprayPuffs;
		bool  bSkipEmission     = false;
	};

	// Route B-v3: Live 3D world-space rear-lamp emitter for analytical inverse-square/HG spray ruby backscatter (0 clamping).
	struct FWetSprayRearLampSample
	{
		FVector RearLampPosCm = FVector(0.0, 0.0, -50000.0);
		FVector RearDir = FVector(-1.0, 0.0, 0.0); // unit vector pointing aft behind car
		float RubyPower = 0.0f;                    // combined continuous idle taillight + brake + 4 Hz FIA rain strobe
		float HalfWidthCm = 58.0f;                 // half spacing between dual tail bars
	};

	// Route B-v3: Per-car wheel kinematics & puddle depth driving NS_TourSprayDropletsGPU (10.5k ballistic droplets & bow-waves).
	struct FWetSprayGpuCarSample
	{
		FVector RearLeftCm = FVector(0.0, 0.0, -50000.0);
		FVector RearRightCm = FVector(0.0, 0.0, -50000.0);
		FVector FrontLeftCm = FVector(0.0, 0.0, -50000.0);
		FVector FrontRightCm = FVector(0.0, 0.0, -50000.0);
		FVector CarFwd = FVector::ForwardVector;
		FVector CarRight = FVector::RightVector;
		float SpeedCmS = 0.0f;
		float WetIntensity = 0.0f;
		float PuddleNorm = 0.0f;
		float RubyPower = 0.0f;
		bool bIsFocusCar = false;
	};

	// Visuals 3.1B: Read-only physical underbody bottoming & suspension packer state driving dry-track sparks.
	struct FUndertrayBottomingSample
	{
		bool bIsGt3                  = false;
		bool bShowroomOrFrozen       = false;
		bool bOnDryHardSurface       = false;
		float SpeedMps               = 0.0f;
		float GlobalWetness          = 0.0f;
		float FloorContactForceN     = 0.0f; // N, exact 960 Hz Chaos Ledger.Floor.Z
		float MaxBumpStopN           = 0.0f; // N, max dry-wheel Patches[C].BumpStopN
		float MaxCompressionTravelM  = 0.0f; // m, max dry-wheel Patches[C].TravelM
		FVector OriginWorldCm        = FVector::ZeroVector;
		FVector CarForward           = FVector::ForwardVector;
		FVector CarRight             = FVector::RightVector;
		FVector SurfaceNormal        = FVector::UpVector;
		FVector CarVelocityCmS       = FVector::ZeroVector;
	};

	UNREALTOUR_API float EvaluateUndertrayBottomingIntensity(const FUndertrayBottomingSample& Sample);
	UNREALTOUR_API FQualityBudget ResolveQualityBudget(TourSettings::EQualityPreset Quality);
	UNREALTOUR_API float ComputeWetSprayCullDistCm(float CameraFovDeg);
	UNREALTOUR_API FWetSprayPackQuota EvaluateWetSprayPackQuota(
		bool bIsFocusCar,
		int32 ForwardPackCarCount,
		int32 ForwardRivalRank,
		bool bBehindCamera,
		int32 BaseQualityPoolBudget);
	bool IsTireEffectsCVarEnabled();
}

/**
 * Zero-allocation chunked ring-buffered dynamic skidmark ribbon pool.
 * Stores up to 4,096 quads across 8 logical 512-quad dirty-tracked chunks,
 * uploaded across at most 2 UProceduralMeshComponent sections (<= 2 draw calls).
 */
struct UNREALTOUR_API FTourSkidmarkRibbonPool
{
public:
	void Initialize();
	void Reset();
	void SetActiveQuadBudget(int32 QuadBudget);

	void StepCar(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
		bool bIsFocusCar, float DistanceToCameraCm, float DeltaSeconds);

	void CommitToMesh(UTourVfxQuadMeshComponent* Mesh, UMaterialInstanceDynamic* MID, bool bVisible);

	// Diagnostics & deterministic test accessors.
	bool IsInitialized() const { return bInitialized; }
	int32 GetActiveQuadBudget() const { return ActiveQuadBudget; }
	uint64 GetTotalQuadsEmitted() const { return TotalQuadsEmitted; }
	int32 GetWriteCursor() const { return WriteCursor; }
	int32 GetVisibleSectionCount() const { return VisibleSectionCount; }
	int32 GetLastUploadedSectionCount() const { return LastUploadedSectionCount; }
	int32 GetDirtyChunkCount() const;
	uint64 GetAllocatedBytes() const;
	bool HasFiniteVertices() const;
	double GetMaxQuadEdgeLengthCm() const;
	float GetLastEmittedQuadAlpha() const { return LastEmittedQuadAlpha; }
	float GetMaxActiveQuadAlpha() const;
	FLinearColor GetLastEmittedRubberColor() const { return LastEmittedRubberColor; }

private:
	struct FWheelRibbonCursor
	{
		bool bActive = false;
		FVector LastCenter = FVector::ZeroVector;
		FVector LastLeft = FVector::ZeroVector;
		FVector LastRight = FVector::ZeroVector;
		FVector LastNormal = FVector::UpVector;
		FLinearColor LastColor = FLinearColor(0.005f, 0.005f, 0.006f, 0.f);
		float LastDistM = 0.f;
		float LastSmear = 0.f;
		double LastSampleTimeS = -10.0;
		double LastStandstillPadTimeS = -10.0;
		float DirtCarryOver = 0.f;
		TourSlip::ESurfaceKind DirtSource = TourSlip::ESurfaceKind::Gravel;
	};

	struct FCarSlot
	{
		bool bUsed = false;
		uint32 CarId = 0;
		double LastSeenTimeS = -10.0;
		FWheelRibbonCursor Wheels[TourTireEffects::Constants::WheelsPerCar];
	};

	struct FSectionBuffers
	{
		TArray<FVector> Vertices;
		TArray<int32> Indices;
		TArray<FVector> Normals;
		TArray<FVector2D> UV0;
		TArray<FVector2D> UV1;
		TArray<FLinearColor> Colors;
		bool bSectionCreated = false;
		bool bHasGeometry = false;
		bool bVisible = false;
		bool bDirty = false;
	};

	int32 FindOrAllocateCarSlot(uint32 CarId);
	void EmitQuad(const FVector& V0, const FVector& V1, const FVector& V2, const FVector& V3,
		const FVector& Normal, float UDist0, float UDist1, float Smear0, float Smear1,
		const FLinearColor& Color0, const FLinearColor& Color1);
	void ClearSectionVertices(FSectionBuffers& Sec);

	bool bInitialized = false;
	int32 ActiveQuadBudget = TourTireEffects::Constants::MaxSkidQuads;
	int32 WriteCursor = 0;
	uint64 TotalQuadsEmitted = 0;
	double SimTimeS = 0.0;
	int32 VisibleSectionCount = 0;
	int32 LastUploadedSectionCount = 0;
	float LastEmittedQuadAlpha = 0.f;
	FLinearColor LastEmittedRubberColor = FLinearColor(0.005f, 0.005f, 0.006f, 0.f);

	FCarSlot CarSlots[TourTireEffects::Constants::MaxTrackedCars];
	bool ChunkDirty[TourTireEffects::Constants::SkidNumChunks] = {};
	FSectionBuffers Sections[TourTireEffects::Constants::SkidNumGpuSections];
};

/**
 * Zero-allocation single-draw-call pooled tire smoke, gravel dust, grass mist,
 * and wet spray camera-facing billboard pool (up to 384 puffs = 1 draw call).
 */
struct UNREALTOUR_API FTourSmokePlumePool
{
public:
	void Initialize();
	void Reset();
	void SetActivePuffBudget(int32 PuffBudget);
	void SetSuppressLegacyWetSpray(bool bInSuppress) { bSuppressLegacyWetSpray = bInSuppress; }

	void StepCar(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
		bool bIsFocusCar, float DistanceToCameraCm, float DeltaSeconds);

	void StepSimulationAndCommit(UTourVfxQuadMeshComponent* Mesh, const FVector& CameraPosCm,
		const FRotator& CameraRot, float DeltaSeconds, bool bVisible);

	// Diagnostics & deterministic test accessors.
	bool IsInitialized() const { return bInitialized; }
	int32 GetActivePuffBudget() const { return ActivePuffBudget; }
	int32 GetActivePuffCount() const { return ActivePuffCount; }
	int32 GetActivePuffCountByKind(TourTireEffects::EPuffKind Kind) const;
	uint64 GetTotalPuffsSpawned() const { return TotalPuffsSpawned; }
	uint64 GetTotalPuffsSpawnedByKind(TourTireEffects::EPuffKind Kind) const;
	int32 GetDrawCallCount() const { return bMeshSectionVisible ? 1 : 0; }
	uint64 GetAllocatedBytes() const;
	bool HasFiniteVertices() const;
	float GetWheelVfxHeat(uint32 CarId, int32 Corner) const;
	float GetLastSpawnedRubberPeakAlpha() const { return LastSpawnedRubberPeakAlpha; }
	float GetMaxActiveRubberPeakAlpha() const;
	float GetMaxActiveRubberEndRadiusCm() const;
	float GetMaxActivePeakAlphaByKind(TourTireEffects::EPuffKind Kind) const;
	float GetMaxActiveEndRadiusCmByKind(TourTireEffects::EPuffKind Kind) const;
	FLinearColor GetLastSpawnedRubberBaseRgb() const { return LastSpawnedRubberBaseRgb; }

private:
	struct FPuff
	{
		bool bAlive = false;
		uint32 OwnerCarId = 0;
		bool bOwnerIsFocus = false;
		TourTireEffects::EPuffKind Kind = TourTireEffects::EPuffKind::None;
		FVector PosCm = FVector::ZeroVector;
		FVector VelCmS = FVector::ZeroVector;
		float AgeS = 0.f;
		float LifetimeS = 1.f;
		float StartRadiusCm = 16.f;
		float EndRadiusCm = 110.f;
		float BuoyancyCmS2 = 30.f;
		float PeakAlpha = 0.25f;
		float RotationRad = 0.f;
		float SpinRateRadS = 0.f;
		float SeedPhase = 0.f;
		FLinearColor BaseRgb = FLinearColor(0.32f, 0.35f, 0.40f, 1.f);
	};

	struct FWheelEmitter
	{
		float SpawnAccum = 0.f;
		float CooldownS = 0.f;
		float VfxHeatNorm = 0.f;     // Per-wheel VFX thermal accumulator [0..1] (SU7 / GT3 / 992 parity)
		float LockupDurationS = 0.f; // Braking lockup persistence timer for instant <0.15 s response
		FVector LastSpawnPosCm = FVector::ZeroVector;
		bool bHasLastSpawn = false;
		uint32 RngState = 0x12345678u;
	};

	struct FCarEmitterSlot
	{
		bool bUsed = false;
		uint32 CarId = 0;
		double LastSeenTimeS = -10.0;
		FWheelEmitter Wheels[TourTireEffects::Constants::WheelsPerCar];
	};

	int32 FindOrAllocateCarSlot(uint32 CarId);
	int32 AcquirePuffSlot(uint32 CarId, bool bIsFocusCar);
	static float NextRand01(uint32& State);

	bool bInitialized = false;
	bool bSectionCreated = false;
	bool bMeshSectionVisible = false;
	bool bSuppressLegacyWetSpray = false;
	int32 ActivePuffBudget = TourTireEffects::Constants::MaxSmokePuffs;
	int32 ActivePuffCount = 0;
	int32 DensePuffCount = 0;
	uint64 TotalPuffsSpawned = 0;
	uint64 SpawnedByKind[5] = {};
	double SimTimeS = 0.0;
	float LastSpawnedRubberPeakAlpha = 0.f;
	FLinearColor LastSpawnedRubberBaseRgb = FLinearColor(0.32f, 0.35f, 0.40f, 1.f);

	FPuff Puffs[TourTireEffects::Constants::MaxSmokePuffs];
	FCarEmitterSlot CarSlots[TourTireEffects::Constants::MaxTrackedCars];

	TArray<FVector> Vertices;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FVector2D> UV1;
	TArray<FLinearColor> Colors;
};

/**
 * Zero-allocation dedicated 1-draw-call 2,048-pool 3-layer ACC-Intense wet tire & diffuser
 * twin-vortex spray system (ContactSplash + RoosterTail + DiffuserVortex).
 * Completely decoupled from RubberSmoke/GravelDust, drops sharply on carved Dynamic Dry Lines,
 * advects with live wind gusts, injects real-time crimson taillight/brake/4Hz FIA rain-light
 * internal backscatter, and uses zero-RT UTourVfxQuadMeshComponent (0.000 ms HWRT BLAS).
 */
struct UNREALTOUR_API FTourWetSprayPool
{
public:
	void Initialize();
	void Reset();
	void SetActivePuffBudget(int32 PuffBudget);
	void SetAdaptivePackPoolCap(int32 PackPoolCap);
	void SetRibbonOnlyRuntime(bool bInRibbonOnly) { bRibbonOnlyRuntime = bInRibbonOnly; }

	void StepCar(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
		bool bIsFocusCar, float DistanceToCameraCm, float CameraFovDeg,
		const float (&LocalWetness)[4], const float (&LocalPuddleNorm)[4], const float (&LocalDryLine)[4],
		bool bRainLightTint, float DeltaSeconds, float RearRedLightDrive = 0.0f,
		const TourTireEffects::FWetSprayPackQuota& PackQuota = TourTireEffects::FWetSprayPackQuota{},
		float RainStrobeDrive = 0.0f);

	void StepSimulationAndCommit(UTourVfxQuadMeshComponent* Mesh, const FVector& CameraPosCm,
		const FRotator& CameraRot, float DeltaSeconds, bool bVisible,
		const FVector3f& WindVelocityMps = FVector3f::ZeroVector);

	bool IsInitialized() const { return bInitialized; }
	int32 GetActivePuffBudget() const { return ActivePuffBudget; }
	int32 GetEffectivePuffBudget() const { return FMath::Min(ActivePuffBudget, AdaptivePackPoolCap); }
	int32 GetActivePuffCount() const { return ActivePuffCount; }
	int32 GetActivePuffCountByLayer(TourTireEffects::EWetSprayLayer Layer) const;
	uint64 GetTotalPuffsSpawned() const { return TotalPuffsSpawned; }
	uint64 GetTotalPuffsSpawnedByLayer(TourTireEffects::EWetSprayLayer Layer) const;
	int32 GetDrawCallCount() const { return bMeshSectionVisible ? 1 : 0; }
	uint64 GetAllocatedBytes() const;
	bool HasFiniteVertices() const;
	float GetMaxActivePeakAlpha() const;
	float GetMaxActiveRivalPeakAlpha() const;
	FLinearColor GetMaxRedActiveBaseRgbByLayer(TourTireEffects::EWetSprayLayer Layer) const;

private:
	struct FSprayPuff
	{
		bool bAlive = false;
		uint32 OwnerCarId = 0;
		bool bOwnerIsFocus = false;
		TourTireEffects::EWetSprayLayer Layer = TourTireEffects::EWetSprayLayer::RoosterTail;
		float VortexSign = 0.f; // -1 = left diffuser vortex, +1 = right diffuser vortex, 0 = non-vortex
		FVector VortexSideAxis = FVector::RightVector;
		FVector PosCm = FVector::ZeroVector;
		FVector VelCmS = FVector::ZeroVector;
		float AgeS = 0.f;
		float LifetimeS = 0.75f;
		float StartRadiusCm = 20.f;
		float EndRadiusCm = 140.f;
		float BuoyancyCmS2 = 18.f;
		float PeakAlpha = 0.22f;
		float RotationRad = 0.f;
		float SpinRateRadS = 0.f;
		float SeedPhase = 0.f;
		FLinearColor BaseRgb = FLinearColor(0.56f, 0.60f, 0.66f, 1.f);
		// Route B: World-anchored vertex-stitched continuous tire water-sheeting ribbon fields (Layer 0)
		bool bIsWaterSheetRibbon = false;
		FVector RibbonPrevPosCm = FVector::ZeroVector;
		FVector RibbonUpAxis = FVector::UpVector;
		FVector RibbonPrevUpAxis = FVector::UpVector;
		float SheetHeightCm = 38.f;
		float PrevSheetHeightCm = 38.f;
		float RibbonU0 = 0.f;
		float RibbonU1 = 1.f;
	};

	struct FWheelSprayEmitter
	{
		float SpawnAccum = 0.f;
		float SplashAccum = 0.f;
		float VortexAccum = 0.f;
		float CooldownS = 0.f;
		FVector LastSpawnPosCm = FVector::ZeroVector;
		FVector LastRibbonPosCm = FVector::ZeroVector;
		FVector LastRibbonUpAxis = FVector::UpVector;
		float LastRibbonHeightCm = 38.f;
		float RibbonDistM = 0.f;
		bool bHasLastSpawn = false;
		bool bHasLastRibbon = false;
		uint32 RngState = 0x9E3779B9u;
	};

	struct FCarSpraySlot
	{
		bool bUsed = false;
		uint32 CarId = 0;
		double LastSeenTimeS = -10.0;
		FWheelSprayEmitter Wheels[TourTireEffects::Constants::WheelsPerCar];
	};

	int32 FindOrAllocateCarSlot(uint32 CarId);
	int32 AcquirePuffSlot(uint32 CarId, bool bIsFocusCar);
	static float NextRand01(uint32& State);

	bool bInitialized = false;
	bool bSectionCreated = false;
	bool bMeshSectionVisible = false;
	bool bRibbonOnlyRuntime = false;
	int32 ActivePuffBudget = TourTireEffects::Constants::MaxWetSprayPuffs;
	int32 AdaptivePackPoolCap = TourTireEffects::Constants::MaxWetSprayPuffs;
	int32 ActivePuffCount = 0;
	int32 DensePuffCount = 0;
	uint64 TotalPuffsSpawned = 0;
	uint64 SpawnedByLayer[3] = {};
	double SimTimeS = 0.0;

	FSprayPuff Puffs[TourTireEffects::Constants::MaxWetSprayPuffs];
	FCarSpraySlot CarSlots[TourTireEffects::Constants::MaxTrackedCars];

	TArray<FVector> Vertices;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FVector2D> UV1;
	TArray<FLinearColor> Colors;
};

/**
 * Visuals 3.1B: Zero-allocation single-draw-call pooled FIA GT3 dry-tarmac titanium undertray
 * sparks (128 velocity-aligned ballistic streak quads, 0 draw calls when idle, zero RT pool).
 * Driven strictly by real physical floor contact (Ledger.Floor) and bump-stop compression
 * (Patches[C].BumpStopN / TravelM) on dry asphalt/kerbs at >= 35 m/s (0 in Showroom/Rain/SU7).
 */
struct UNREALTOUR_API FTourUndertraySparksPool
{
public:
	void Initialize();
	void Reset();

	void StepCar(uint32 CarId, const TourTireEffects::FUndertrayBottomingSample& Sample,
		float DistanceToCameraCm, float DeltaSeconds);

	void StepSimulationAndCommit(UTourVfxQuadMeshComponent* Mesh, const FVector& CameraPosCm,
		float DeltaSeconds, bool bVisible);

	bool IsInitialized() const { return bInitialized; }
	int32 GetActiveSparkCount() const { return ActiveSparkCount; }
	uint64 GetTotalSparksSpawned() const { return TotalSparksSpawned; }
	int32 GetDrawCallCount() const { return bMeshSectionVisible ? 1 : 0; }
	bool HasFiniteVertices() const;

private:
	struct FSpark
	{
		bool bAlive = false;
		FVector PosCm = FVector::ZeroVector;
		FVector VelCmS = FVector::ZeroVector;
		float GroundZCm = 0.0f;
		float AgeS = 0.0f;
		float LifetimeS = 0.20f;
		float HalfWidthCm = 1.1f;
		float Brightness = 1.0f;
	};

	struct FCarSparkEmitter
	{
		bool bUsed = false;
		uint32 CarId = 0;
		double LastSeenTimeS = -10.0;
		float SpawnAccum = 0.0f;
		uint32 RngState = 0x517CC1B7u;
	};

	int32 FindOrAllocateCarSlot(uint32 CarId);
	int32 AcquireSparkSlot();
	static float NextRand01(uint32& State);

	bool bInitialized = false;
	bool bSectionCreated = false;
	bool bMeshSectionVisible = false;
	int32 ActiveSparkCount = 0;
	int32 DenseSparkCount = 0;
	uint64 TotalSparksSpawned = 0;
	double SimTimeS = 0.0;

	FSpark Sparks[TourTireEffects::Constants::MaxSparkStreaks];
	FCarSparkEmitter CarSlots[TourTireEffects::Constants::MaxTrackedCars];

	TArray<FVector> Vertices;
	TArray<int32> Indices;
	TArray<FVector> Normals;
	TArray<FVector2D> UV0;
	TArray<FVector2D> UV1;
	TArray<FLinearColor> Colors;
};

/**
 * Single world-scoped actor owning the zero-plugin procedural skidmark ribbons (<= 2 draw calls),
 * pooled tire smoke / gravel dust billboards (1 draw call), and dedicated 512-pool wet tire spray
 * (1 draw call when wet, 0 when dry).
 * Strictly enforces Item 164 Lumen/DF/Shadow/Velocity anti-ghosting hygiene.
 */
UCLASS(NotBlueprintable, Transient)
class UNREALTOUR_API ATourTireEffectsManager : public AActor
{
	GENERATED_BODY()

public:
	ATourTireEffectsManager();

	void InitializeEffects();
	void ResetEffects();
	void SetEffectsEnabled(bool bEnabled);
	void ApplyQualityBudget(TourSettings::EQualityPreset Quality);
	void SyncSunLighting(UWorld* World);

	void StepCar(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
		bool bIsFocusCar, float DistanceToCameraCm, float DeltaSeconds);
	void StepCarWetSpray(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
		bool bIsFocusCar, float DistanceToCameraCm, float CameraFovDeg,
		const float (&LocalWetness)[4], const float (&LocalPuddleNorm)[4], const float (&LocalDryLine)[4],
		bool bRainLightTint, float DeltaSeconds, float RearRedLightDrive = 0.0f,
		const TourTireEffects::FWetSprayPackQuota& PackQuota = TourTireEffects::FWetSprayPackQuota{},
		float RainStrobeDrive = 0.0f);
	void StepCarUndertraySparks(uint32 CarId, const TourTireEffects::FUndertrayBottomingSample& Sample,
		float DistanceToCameraCm, float DeltaSeconds);
	void SetWetSprayAdaptivePackPoolCap(int32 PackPoolCap);
	void SetWetSprayRibbonOnlyRuntime(bool bRibbonOnly);
	void PushWetSprayRearLamps(TArrayView<const TourTireEffects::FWetSprayRearLampSample> Lamps);
	void UpdateGpuSprayDroplets(const FVector& CameraPosCm, float CameraFovDeg,
		const FVector3f& WindVelocityMps, const FLinearColor& SunAndSkyTint,
		TArrayView<const TourTireEffects::FWetSprayGpuCarSample> Cars, bool bWantActive,
		const FVector& CameraFwd = FVector::ForwardVector);
	void CommitFrame(const FVector& CameraPosCm, const FRotator& CameraRot, float DeltaSeconds,
		const FVector3f& WindVelocityMps = FVector3f::ZeroVector);

	// Inspection & verification helpers.
	UTourVfxQuadMeshComponent* GetSkidmarkComponent() const { return SkidmarkMesh.Get(); }
	UTourVfxQuadMeshComponent* GetSmokeComponent() const { return SmokeMesh.Get(); }
	UTourVfxQuadMeshComponent* GetWetSprayComponent() const { return WetSprayMesh.Get(); }
	UTourVfxQuadMeshComponent* GetUndertraySparksComponent() const { return UndertraySparksMesh.Get(); }
	UMaterialInstanceDynamic* GetSkidmarkMID() const { return SkidmarkMID.Get(); }
	UMaterialInstanceDynamic* GetSmokeMID() const { return SmokeMID.Get(); }
	UMaterialInstanceDynamic* GetWetSprayMID() const { return WetSprayMID.Get(); }
	UMaterialInstanceDynamic* GetUndertraySparksMID() const { return UndertraySparksMID.Get(); }

	const FTourSkidmarkRibbonPool& GetSkidmarkPool() const { return SkidmarkPool; }
	const FTourSmokePlumePool& GetSmokePool() const { return SmokePool; }
	const FTourWetSprayPool& GetWetSprayPool() const { return WetSprayPool; }
	const FTourUndertraySparksPool& GetUndertraySparksPool() const { return UndertraySparksPool; }

	int32 GetSkidmarkDrawCallCount() const { return bEffectsEnabled ? SkidmarkPool.GetVisibleSectionCount() : 0; }
	int32 GetSmokeDrawCallCount() const { return bEffectsEnabled ? SmokePool.GetDrawCallCount() : 0; }
	int32 GetWetSprayDrawCallCount() const { return bEffectsEnabled ? WetSprayPool.GetDrawCallCount() : 0; }
	int32 GetUndertraySparksDrawCallCount() const { return bEffectsEnabled ? UndertraySparksPool.GetDrawCallCount() : 0; }
	int32 GetTotalDrawCallCount() const { return GetSkidmarkDrawCallCount() + GetSmokeDrawCallCount() + GetWetSprayDrawCallCount() + GetUndertraySparksDrawCallCount(); }
	uint64 GetTotalSkidQuadsEmitted() const { return SkidmarkPool.GetTotalQuadsEmitted(); }
	int32 GetActivePuffCount() const { return SmokePool.GetActivePuffCount(); }
	int32 GetActiveWetSprayCount() const { return WetSprayPool.GetActivePuffCount(); }
	int32 GetActiveSparkCount() const { return UndertraySparksPool.GetActiveSparkCount(); }
	bool IsEffectsEnabled() const { return bEffectsEnabled; }
	int32 GetSunSyncUpdateCount() const { return SunSyncUpdateCount; }

protected:
	virtual void BeginPlay() override;

private:
	static void ConfigureVfxMeshComponent(UTourVfxQuadMeshComponent* Mesh);

	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> SkidmarkMesh;
	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> SmokeMesh;
	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> WetSprayMesh;
	UPROPERTY(Transient) TObjectPtr<UTourVfxQuadMeshComponent> UndertraySparksMesh;
	UPROPERTY(Transient) TObjectPtr<UNiagaraComponent> SprayDropletNiagaraComp;
	UPROPERTY(Transient) TObjectPtr<UNiagaraSystem> SprayDropletNiagaraSystem;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> SkidmarkMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> SmokeMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> WetSprayMID;
	UPROPERTY(Transient) TObjectPtr<UMaterialInstanceDynamic> UndertraySparksMID;

	FTourSkidmarkRibbonPool SkidmarkPool;
	FTourSmokePlumePool SmokePool;
	FTourWetSprayPool WetSprayPool;
	FTourUndertraySparksPool UndertraySparksPool;
	TourSettings::EQualityPreset AppliedQuality = TourSettings::EQualityPreset::Epic;
	bool bInitialized = false;
	bool bEffectsEnabled = true;
	bool bSprayNiagaraInitialized = false;
	bool bSprayNiagaraActive = false;
	bool bWetSprayRearLampsActive = false;
	int32 SunSyncUpdateCount = 0;
	FLinearColor LastSyncedSunColor = FLinearColor(-1.f, -1.f, -1.f, -1.f);
	FLinearColor LastSyncedSkyTint  = FLinearColor(-1.f, -1.f, -1.f, -1.f);
	FVector LastSyncedSunDir        = FVector::ZeroVector;
	TWeakObjectPtr<class UDirectionalLightComponent> CachedSunLight;
};

/**
 * Self-contained world subsystem that automatically binds ATourTireEffectsManager to every
 * active ATourDriver in game/PIE worlds without touching TourMode.h/.cpp or Mode/TourModeDrive.cpp.
 */
UCLASS()
class UNREALTOUR_API UTourTireEffectsSubsystem : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual bool ShouldCreateSubsystem(UObject* Outer) const override;
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual bool IsTickableInEditor() const override { return false; }
	virtual TStatId GetStatId() const override;

	ATourTireEffectsManager* GetManager() const { return Manager.Get(); }
	ATourTireEffectsManager* EnsureManager();

private:
	UPROPERTY(Transient) TObjectPtr<ATourTireEffectsManager> Manager;
	bool bWasInMenu = false;
	TMap<uint32, TWeakObjectPtr<class ATourCarBody>> CachedCarBodies;
	TArray<AActor*> AttachedActorsScratch;
#if WITH_DEV_AUTOMATION_TESTS
	bool bVfxShotChecked = false;
	bool bVfxShotActive = false;
	FString VfxShotOutDir;
	int32 VfxShotStage = 0;
	int32 VfxShotStageFrames = 0;
#endif
};
