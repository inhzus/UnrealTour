#include "TourTireEffects.h"
#include "TourVfxQuadMeshComponent.h"
#include "TourWeatherSubsystem.h"

#include "../TourMode.h"
#include "../Track/TourTrack.h"
#include "../Track/TourTrackWetnessTypes.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "../Vehicle/TourCarBody.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/DirectionalLightComponent.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "NiagaraComponent.h"
#include "NiagaraSystem.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "ShaderCompiler.h"
#include "UnrealClient.h"
#endif

namespace TourTireEffects
{
	static TAutoConsoleVariable<int32> CVarTourTireEffects(
		TEXT("tour.Vfx.TireEffects"),
		1,
		TEXT("Enable/disable unified dynamic tire skidmark ribbons and tire smoke/gravel dust plumes (0=off, 1=on)."),
		ECVF_Default);

	bool IsTireEffectsCVarEnabled()
	{
		return CVarTourTireEffects.GetValueOnAnyThread() != 0;
	}

	float EvaluateUndertrayBottomingIntensity(const FUndertrayBottomingSample& Sample)
	{
		using namespace Constants;
		if (!Sample.bIsGt3 || Sample.bShowroomOrFrozen || !Sample.bOnDryHardSurface)
		{
			return 0.0f;
		}
		if (!FMath::IsFinite(Sample.GlobalWetness) || Sample.GlobalWetness > SparkMaxGlobalWetness)
		{
			return 0.0f;
		}
		if (!FMath::IsFinite(Sample.SpeedMps) || Sample.SpeedMps < SparkMinSpeedMps)
		{
			return 0.0f;
		}

		const float SpeedGate = TourSlip::SmoothStep(SparkMinSpeedMps, SparkFullSpeedMps, Sample.SpeedMps);
		const float SafeFloorN = FMath::IsFinite(Sample.FloorContactForceN) ? FMath::Max(0.0f, Sample.FloorContactForceN) : 0.0f;
		const float FloorDrive = TourSlip::SmoothStep(SparkFloorForceOnsetN, SparkFloorForceFullN, SafeFloorN);

		float PackerDrive = 0.0f;
		if (FMath::IsFinite(Sample.MaxCompressionTravelM) && Sample.MaxCompressionTravelM >= SparkMinTravelM
			&& FMath::IsFinite(Sample.MaxBumpStopN))
		{
			PackerDrive = TourSlip::SmoothStep(SparkBumpStopOnsetN, SparkBumpStopFullN, FMath::Max(0.0f, Sample.MaxBumpStopN));
		}

		const float ContactDrive = FMath::Max(FloorDrive, PackerDrive * 0.85f);
		return FMath::Clamp(SpeedGate * ContactDrive, 0.0f, 1.0f);
	}

	FQualityBudget ResolveQualityBudget(TourSettings::EQualityPreset Quality)
	{
		// Item 458 M3 Scalability: Low 0.25x (512), Med 0.50x (1024), High 0.75x (1536), Epic 1.0x (2048).
		switch (Quality)
		{
		case TourSettings::EQualityPreset::Low:
			return { 1024, 128, Constants::MaxWetSprayPuffs / 4 };
		case TourSettings::EQualityPreset::Medium:
			return { 2048, 192, Constants::MaxWetSprayPuffs / 2 };
		case TourSettings::EQualityPreset::High:
			return { 3072, 256, (Constants::MaxWetSprayPuffs * 3) / 4 };
		case TourSettings::EQualityPreset::Epic:
		case TourSettings::EQualityPreset::Cinematic:
		case TourSettings::EQualityPreset::EngineDefault:
		default:
			return { Constants::MaxSkidQuads, Constants::MaxSmokePuffs, Constants::MaxWetSprayPuffs };
		}
	}

	float ComputeWetSprayCullDistCm(float CameraFovDeg)
	{
		const float SafeFov = (FMath::IsFinite(CameraFovDeg) && CameraFovDeg > 5.0f) ? CameraFovDeg : 75.0f;
		const float FovScale = FMath::Clamp(75.0f / SafeFov, 1.0f, 2.0f);
		return FMath::Min(Constants::WetSprayBaseCullDistCm * FovScale, Constants::WetSprayMaxCullDistCm);
	}

	FWetSprayPackQuota EvaluateWetSprayPackQuota(
		bool bIsFocusCar,
		int32 ForwardPackCarCount,
		int32 ForwardRivalRank,
		bool bBehindCamera,
		int32 BaseQualityPoolBudget)
	{
		using namespace Constants;
		const int32 SafeBaseBudget = FMath::Clamp(BaseQualityPoolBudget, 64, MaxWetSprayPuffs);
		const bool bCongestedPack = (ForwardPackCarCount >= WetSprayDensityQuotaMinCars);

		FWetSprayPackQuota Out;
		Out.EffectivePoolCap = bCongestedPack
			? FMath::Min(SafeBaseBudget, WetSprayCongestedActivePoolCap)
			: SafeBaseBudget;

		// Focus car ALWAYS keeps 100% full wet spray morphology & emission.
		if (bIsFocusCar)
		{
			return Out;
		}

		// Skip off-screen rival emission strictly behind the camera (> 6 m behind).
		if (bBehindCamera)
		{
			Out.bSkipEmission = true;
			Out.SpawnRateScale = 0.0f;
			return Out;
		}

		// Light traffic (< 4 forward rivals within 45 m) or nearest 1-2 forward rivals keep 100% full volume.
		if (!bCongestedPack || (ForwardRivalRank >= 0 && ForwardRivalRank < WetSprayFullBudgetNearestRivals))
		{
			return Out;
		}

		// Dense pack (3rd+ rival ahead or peripheral mid/far rivals): smoothly taper spawn & DiffuserVortex radius
		// so trailing 6-8 car launches curb 10-25x fullscreen overdraw without thinning close-following wake.
		const int32 TaperStep = (ForwardRivalRank >= WetSprayFullBudgetNearestRivals)
			? (ForwardRivalRank - WetSprayFullBudgetNearestRivals)
			: 2;
		static constexpr float RateSteps[]   = { 0.65f, 0.50f, 0.38f };
		static constexpr float RadiusSteps[] = { 0.78f, 0.68f, 0.60f };
		const int32 ClampedStep = FMath::Clamp(TaperStep, 0, int32(UE_ARRAY_COUNT(RateSteps)) - 1);
		Out.SpawnRateScale = RateSteps[ClampedStep];
		Out.VortexRadiusScale = RadiusSteps[ClampedStep];
		return Out;
	}

	namespace
	{
		bool IsFiniteVec(const FVector& V)
		{
			return FMath::IsFinite(V.X) && FMath::IsFinite(V.Y) && FMath::IsFinite(V.Z);
		}
	}
}

// ============================================================================
// FTourSkidmarkRibbonPool
// ============================================================================

void FTourSkidmarkRibbonPool::Initialize()
{
	using namespace TourTireEffects::Constants;
	if (bInitialized)
	{
		Reset();
		return;
	}

	for (int32 SecIdx = 0; SecIdx < SkidNumGpuSections; ++SecIdx)
	{
		FSectionBuffers& Sec = Sections[SecIdx];
		const int32 NumVerts = SkidQuadsPerSection * 4;
		const int32 NumIndices = SkidQuadsPerSection * 6;

		Sec.Vertices.SetNumZeroed(NumVerts);
		Sec.Normals.Init(FVector::UpVector, NumVerts);
		Sec.UV0.SetNumZeroed(NumVerts);
		Sec.UV1.SetNumZeroed(NumVerts);
		Sec.Colors.Init(FLinearColor(0.005f, 0.005f, 0.006f, 0.f), NumVerts);
		Sec.Indices.SetNumUninitialized(NumIndices);

		for (int32 Q = 0; Q < SkidQuadsPerSection; ++Q)
		{
			const int32 BaseV = Q * 4;
			const int32 BaseI = Q * 6;
			Sec.Indices[BaseI + 0] = BaseV + 0;
			Sec.Indices[BaseI + 1] = BaseV + 1;
			Sec.Indices[BaseI + 2] = BaseV + 2;
			Sec.Indices[BaseI + 3] = BaseV + 0;
			Sec.Indices[BaseI + 4] = BaseV + 2;
			Sec.Indices[BaseI + 5] = BaseV + 3;
		}

		Sec.bSectionCreated = false;
		Sec.bHasGeometry = false;
		Sec.bVisible = false;
		Sec.bDirty = false;
	}

	bInitialized = true;
	ActiveQuadBudget = MaxSkidQuads;
	WriteCursor = 0;
	TotalQuadsEmitted = 0;
	SimTimeS = 0.0;
	VisibleSectionCount = 0;
	LastUploadedSectionCount = 0;
	LastEmittedQuadAlpha = 0.f;
	LastEmittedRubberColor = FLinearColor(0.005f, 0.005f, 0.006f, 0.f);
	for (bool& bD : ChunkDirty) { bD = false; }
	for (FCarSlot& Slot : CarSlots) { Slot = FCarSlot{}; }
}

void FTourSkidmarkRibbonPool::ClearSectionVertices(FSectionBuffers& Sec)
{
	const int32 NumVerts = Sec.Vertices.Num();
	for (int32 I = 0; I < NumVerts; ++I)
	{
		Sec.Vertices[I] = FVector::ZeroVector;
		Sec.Normals[I] = FVector::UpVector;
		Sec.UV0[I] = FVector2D::ZeroVector;
		Sec.UV1[I] = FVector2D::ZeroVector;
		Sec.Colors[I] = FLinearColor(0.005f, 0.005f, 0.006f, 0.f);
	}
	Sec.bHasGeometry = false;
	Sec.bDirty = Sec.bSectionCreated;
}

void FTourSkidmarkRibbonPool::Reset()
{
	if (!bInitialized)
	{
		Initialize();
		return;
	}

	WriteCursor = 0;
	TotalQuadsEmitted = 0;
	SimTimeS = 0.0;
	LastUploadedSectionCount = 0;
	LastEmittedQuadAlpha = 0.f;
	LastEmittedRubberColor = FLinearColor(0.005f, 0.005f, 0.006f, 0.f);
	for (bool& bD : ChunkDirty) { bD = false; }
	for (FCarSlot& Slot : CarSlots) { Slot = FCarSlot{}; }
	for (FSectionBuffers& Sec : Sections)
	{
		ClearSectionVertices(Sec);
	}
}

void FTourSkidmarkRibbonPool::SetActiveQuadBudget(int32 QuadBudget)
{
	using namespace TourTireEffects::Constants;
	ActiveQuadBudget = FMath::Clamp(QuadBudget, SkidQuadsPerChunk, MaxSkidQuads);
	if (WriteCursor >= ActiveQuadBudget)
	{
		WriteCursor %= ActiveQuadBudget;
	}
}

int32 FTourSkidmarkRibbonPool::FindOrAllocateCarSlot(uint32 CarId)
{
	using namespace TourTireEffects::Constants;
	int32 FreeIdx = INDEX_NONE;
	int32 OldestIdx = 0;
	double OldestTime = CarSlots[0].LastSeenTimeS;

	for (int32 I = 0; I < MaxTrackedCars; ++I)
	{
		if (CarSlots[I].bUsed && CarSlots[I].CarId == CarId)
		{
			CarSlots[I].LastSeenTimeS = SimTimeS;
			return I;
		}
		if (!CarSlots[I].bUsed && FreeIdx == INDEX_NONE)
		{
			FreeIdx = I;
		}
		if (CarSlots[I].LastSeenTimeS < OldestTime)
		{
			OldestTime = CarSlots[I].LastSeenTimeS;
			OldestIdx = I;
		}
	}

	const int32 Target = (FreeIdx != INDEX_NONE) ? FreeIdx : OldestIdx;
	CarSlots[Target] = FCarSlot{};
	CarSlots[Target].bUsed = true;
	CarSlots[Target].CarId = CarId;
	CarSlots[Target].LastSeenTimeS = SimTimeS;
	return Target;
}

void FTourSkidmarkRibbonPool::EmitQuad(const FVector& V0, const FVector& V1, const FVector& V2, const FVector& V3,
	const FVector& Normal, float UDist0, float UDist1, float Smear0, float Smear1,
	const FLinearColor& Color0, const FLinearColor& Color1)
{
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		return;
	}
	if (!TourTireEffects::IsFiniteVec(V0) || !TourTireEffects::IsFiniteVec(V1) ||
		!TourTireEffects::IsFiniteVec(V2) || !TourTireEffects::IsFiniteVec(V3))
	{
		return;
	}

	const int32 GlobalQuadIdx = WriteCursor % ActiveQuadBudget;
	const int32 SecIdx = GlobalQuadIdx / SkidQuadsPerSection;
	const int32 LocalQuadIdx = GlobalQuadIdx % SkidQuadsPerSection;
	const int32 ChunkIdx = GlobalQuadIdx / SkidQuadsPerChunk;
	if (SecIdx < 0 || SecIdx >= SkidNumGpuSections)
	{
		return;
	}

	FSectionBuffers& Sec = Sections[SecIdx];
	const int32 BaseV = LocalQuadIdx * 4;
	if (BaseV + 3 >= Sec.Vertices.Num())
	{
		return;
	}

	// Verify UE left-handed front-facing winding relative to upward contact normal:
	// front-facing quads have ((P1 - P0) ^ (P2 - P0)) | Normal < 0.
	FVector Q0 = V0;
	FVector Q1 = V1;
	FVector Q2 = V2;
	FVector Q3 = V3;
	const FVector Cross = (Q1 - Q0) ^ (Q2 - Q0);
	if ((Cross | Normal) > 0.0)
	{
		Swap(Q0, Q1);
		Swap(Q3, Q2);
	}

	++TotalQuadsEmitted;
	const float SerialF = static_cast<float>(TotalQuadsEmitted);

	Sec.Vertices[BaseV + 0] = Q0;
	Sec.Vertices[BaseV + 1] = Q1;
	Sec.Vertices[BaseV + 2] = Q2;
	Sec.Vertices[BaseV + 3] = Q3;

	Sec.Normals[BaseV + 0] = Normal;
	Sec.Normals[BaseV + 1] = Normal;
	Sec.Normals[BaseV + 2] = Normal;
	Sec.Normals[BaseV + 3] = Normal;

	// UV0.x = [0..1] across tire tread width (soft lateral edge falloff in M_DynamicSkidmark);
	// UV0.y = cumulative distance along ribbon (m) for subtle longitudinal tire-grain texture.
	Sec.UV0[BaseV + 0] = FVector2D(0.0, UDist0);
	Sec.UV0[BaseV + 1] = FVector2D(1.0, UDist0);
	Sec.UV0[BaseV + 2] = FVector2D(1.0, UDist1);
	Sec.UV0[BaseV + 3] = FVector2D(0.0, UDist1);

	// UV1.x = monotonic ring serial (zero-CPU oldest-10% tail fade in M_DynamicSkidmark);
	// UV1.y = lateral drift smear factor [0..1].
	Sec.UV1[BaseV + 0] = FVector2D(SerialF, Smear0);
	Sec.UV1[BaseV + 1] = FVector2D(SerialF, Smear0);
	Sec.UV1[BaseV + 2] = FVector2D(SerialF, Smear1);
	Sec.UV1[BaseV + 3] = FVector2D(SerialF, Smear1);

	Sec.Colors[BaseV + 0] = Color0;
	Sec.Colors[BaseV + 1] = Color0;
	Sec.Colors[BaseV + 2] = Color1;
	Sec.Colors[BaseV + 3] = Color1;

	LastEmittedQuadAlpha = FMath::Max(Color0.A, Color1.A);
	LastEmittedRubberColor = Color1;

	Sec.bHasGeometry = true;
	Sec.bDirty = true;
	if (ChunkIdx >= 0 && ChunkIdx < SkidNumChunks)
	{
		ChunkDirty[ChunkIdx] = true;
	}

	WriteCursor = (GlobalQuadIdx + 1) % ActiveQuadBudget;
}

void FTourSkidmarkRibbonPool::StepCar(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
	bool bIsFocusCar, float DistanceToCameraCm, float DeltaSeconds)
{
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		Initialize();
	}

	const float SafeDt = FMath::Clamp(DeltaSeconds, 0.f, 0.25f);
	if (bIsFocusCar || CarSlots[0].CarId == CarId || !CarSlots[0].bUsed)
	{
		SimTimeS += SafeDt;
	}

	const int32 SlotIdx = FindOrAllocateCarSlot(CarId);
	FCarSlot& Car = CarSlots[SlotIdx];

	// Strict < 60 m rival LOD culling.
	const bool bCulledRival = (!bIsFocusCar && DistanceToCameraCm >= RivalCullDistCm);
	if (bCulledRival)
	{
		for (int32 Corner = 0; Corner < WheelsPerCar; ++Corner)
		{
			Car.Wheels[Corner].bActive = false;
		}
		return;
	}

	const bool bMidRival = (!bIsFocusCar && DistanceToCameraCm >= RivalMidLodDistCm);

	for (int32 Corner = 0; Corner < WheelsPerCar; ++Corner)
	{
		const TourSlip::FWheelSlipVfxAudioState& W = Wheels[Corner];
		FWheelRibbonCursor& Cursor = Car.Wheels[Corner];

		// Update per-wheel dirty-tire carry-over from gravel/grass onto tarmac (Item 195 interop).
		if (W.bSupported != 0 && W.FzN > TourSlip::Constants::LoadGateOnsetN)
		{
			if (W.SurfaceKind == TourSlip::ESurfaceKind::Gravel)
			{
				Cursor.DirtCarryOver = 1.0f;
				Cursor.DirtSource = TourSlip::ESurfaceKind::Gravel;
			}
			else if (W.SurfaceKind == TourSlip::ESurfaceKind::Grass)
			{
				if (Cursor.DirtCarryOver < 0.55f)
				{
					Cursor.DirtCarryOver = 0.55f;
					Cursor.DirtSource = TourSlip::ESurfaceKind::Grass;
				}
			}
			else if (Cursor.DirtCarryOver > 0.f)
			{
				const float RollDistCm = FMath::Max(FMath::Abs(W.RoadSpeedMps), FMath::Abs(W.WheelOmegaRad * W.WheelRadiusM)) * SafeDt * 100.f;
				Cursor.DirtCarryOver = FMath::Max(0.f, Cursor.DirtCarryOver - RollDistCm / DirtCarryDecayDistCm);
			}
		}

		// Contact geometry sanitization.
		const FVector RawPos(W.ContactPointCm);
		const FVector RawNorm(W.ContactNormal);
		if (W.bSupported == 0 || W.FzN <= TourSlip::Constants::LoadGateOnsetN ||
			!TourTireEffects::IsFiniteVec(RawPos) || !TourTireEffects::IsFiniteVec(RawNorm))
		{
			Cursor.bActive = false;
			continue;
		}

		const FVector Normal = RawNorm.GetSafeNormal(1e-4, FVector::UpVector);
		const bool bOnKerb = (W.KerbFraction > KerbFractionThreshold) || (W.SurfaceKind == TourSlip::ESurfaceKind::Kerb);
		const float NormalOffsetCm = bOnKerb ? KerbNormalOffsetCm : AsphaltNormalOffsetCm;
		const FVector Center = RawPos + Normal * NormalOffsetCm;

		// Physical intensity & surface tint calculation.
		const float RubberI = FMath::Max3(W.BurnoutIntensity, W.DriftIntensity, W.LockupIntensity);
		const bool bOnLoose = (W.SurfaceKind == TourSlip::ESurfaceKind::Gravel || W.SurfaceKind == TourSlip::ESurfaceKind::Grass);
		const float OffTrackI = bOnLoose
			? (W.GravelDustIntensity * 0.72f)
			: (Cursor.DirtCarryOver * 0.52f);
		const float CombinedI = FMath::Max(RubberI, OffTrackI);

		const float Threshold = Cursor.bActive ? SkidDeactivateThresh : SkidActivateThresh;
		if (CombinedI < Threshold)
		{
			Cursor.bActive = false;
			continue;
		}

		// Break continuity cleanly on teleport/grid-reset (> 2.5 m), time gap, or sharp normal flip.
		if (Cursor.bActive)
		{
			const double DistSqCm = FVector::DistSquared(Center, Cursor.LastCenter);
			const bool bTeleported = (DistSqCm > FMath::Square(double(TeleportBreakDistCm)));
			const bool bTimeGap = (SimTimeS - Cursor.LastSampleTimeS > double(MaxRibbonTimeGapS));
			const bool bNormalFlip = ((Normal | Cursor.LastNormal) < double(MinRibbonNormalDot));
			if (bTeleported || bTimeGap || bNormalFlip)
			{
				Cursor.bActive = false;
			}
		}

		// Compute tire heading projected onto the contact plane.
		FVector LongAxis = FVector(W.WheelLongAxis);
		if (!TourTireEffects::IsFiniteVec(LongAxis))
		{
			LongAxis = FVector::ForwardVector;
		}
		LongAxis = (LongAxis - Normal * (LongAxis | Normal)).GetSafeNormal(1e-4, FVector::ForwardVector);

		// Compute effective ribbon width from physical TireWidthM + organic drift smear.
		const float BaseWidthCm = FMath::Clamp(W.TireWidthM, 0.15f, 0.50f) * 100.f;
		const float SinAlpha = FMath::Sin(FMath::Min(FMath::Abs(W.SlipAngleRad), UE_HALF_PI));
		const float DriftSmear = FMath::Clamp(W.DriftIntensity * 0.75f + SinAlpha * 0.50f, 0.f, 1.f);
		const float EffectiveWidthCm = BaseWidthCm * (1.f + DriftWidthBoostFactor * SinAlpha);
		const float HalfW = EffectiveWidthCm * 0.5f;

		// Physical rubber/dirt RGBA color driven by SlipPowerW, T_flash, and surface kind
		// (Option B: clear Audio -> Dynamic Skidmarks -> Smoke staging with SU7 / GT3 / 992 parity).
		const float FlashNorm = TourSlip::SmoothStep(80.f, 135.f, W.T_flash);
		const float PowerNorm = TourSlip::SmoothStep(
			TourSlip::Constants::BurnoutPowerOnsetW,
			TourSlip::Constants::BurnoutPowerFullW,
			FMath::Max(0.f, W.SlipPowerW));
		const float EnergyFactor = 0.86f + 0.14f * FMath::Max(FlashNorm, PowerNorm);
		const float WetScale = (W.SurfaceKind == TourSlip::ESurfaceKind::WetAsphalt) ? 0.65f : 1.0f;
		const float SlipCurve = FMath::Pow(FMath::Clamp(RubberI, 0.f, 1.f), 0.60f);
		const float RawRubberAlpha = FMath::Lerp(0.18f, 0.90f, SlipCurve);
		const float RubberAlpha = (RubberI > SkidDeactivateThresh)
			? FMath::Clamp(RawRubberAlpha * EnergyFactor * WetScale, 0.f, 0.88f)
			: 0.f;
		const float DirtAlpha = (OffTrackI > SkidDeactivateThresh)
			? FMath::Clamp(0.18f + 0.56f * OffTrackI, 0.f, 0.72f)
			: 0.f;

		// Deep vulcanized carbon-black rubber (0.005 linear) stays crisp on both sunlit (~0.12)
		// and shadowed (~0.025) asphalt without clipping or washing out.
		const FLinearColor RubberRgb(0.005f, 0.005f, 0.006f, 1.f);
		const FLinearColor GravelRgb(0.24f, 0.21f, 0.16f, 1.f);
		const FLinearColor GrassRgb(0.15f, 0.17f, 0.10f, 1.f);
		const FLinearColor DirtRgb = (W.SurfaceKind == TourSlip::ESurfaceKind::Grass ||
			(!bOnLoose && Cursor.DirtSource == TourSlip::ESurfaceKind::Grass))
			? GrassRgb
			: GravelRgb;

		const float DirtBlend = (RubberAlpha + DirtAlpha > 1e-4f)
			? FMath::Clamp(DirtAlpha / (RubberAlpha + DirtAlpha), 0.f, 1.f)
			: (bOnLoose ? 1.f : 0.f);
		FLinearColor VertexColor = FMath::Lerp(RubberRgb, DirtRgb, DirtBlend);
		VertexColor.A = FMath::Max(RubberAlpha, DirtAlpha);

		const bool bStandstillBurnout = (W.BurnoutIntensity > 0.25f && FMath::Abs(W.RoadSpeedMps) < 0.8f);

		if (!Cursor.bActive)
		{
			FVector TravelDir = LongAxis;
			const FVector HubVel(W.WheelVelWorldMps);
			if (TourTireEffects::IsFiniteVec(HubVel))
			{
				const FVector PlanarVel = HubVel - Normal * (HubVel | Normal);
				if (PlanarVel.SizeSquared() > 0.25)
				{
					TravelDir = PlanarVel.GetSafeNormal();
				}
			}

			FVector SideAxis = (Normal ^ TravelDir).GetSafeNormal(1e-4, FVector::RightVector);
			const FVector CurrLeft = Center - SideAxis * HalfW;
			const FVector CurrRight = Center + SideAxis * HalfW;

			if (bStandstillBurnout)
			{
				// Lay down a grounded stationary burnout contact-patch rubber pad at 0 km/h.
				const FVector PadStart = Center - LongAxis * StandstillPadHalfCm;
				const FVector PadEnd = Center + LongAxis * StandstillPadHalfCm;
				const FVector PadSide = (Normal ^ LongAxis).GetSafeNormal(1e-4, FVector::RightVector);
				const FVector P0 = PadStart - PadSide * HalfW;
				const FVector P1 = PadStart + PadSide * HalfW;
				const FVector P2 = PadEnd + PadSide * HalfW;
				const FVector P3 = PadEnd - PadSide * HalfW;

				EmitQuad(P0, P1, P2, P3, Normal, 0.f, StandstillPadHalfCm * 0.02f, DriftSmear, DriftSmear, VertexColor, VertexColor);

				Cursor.bActive = true;
				Cursor.LastCenter = PadEnd;
				Cursor.LastLeft = P3;
				Cursor.LastRight = P2;
				Cursor.LastNormal = Normal;
				Cursor.LastColor = VertexColor;
				Cursor.LastDistM = StandstillPadHalfCm * 0.02f;
				Cursor.LastSmear = DriftSmear;
				Cursor.LastSampleTimeS = SimTimeS;
				Cursor.LastStandstillPadTimeS = SimTimeS;
			}
			else
			{
				// Start a fresh disconnected ribbon cursor; next step >= StepDistCm emits the first quad.
				Cursor.bActive = true;
				Cursor.LastCenter = Center;
				Cursor.LastLeft = CurrLeft;
				Cursor.LastRight = CurrRight;
				Cursor.LastNormal = Normal;
				Cursor.LastColor = VertexColor;
				Cursor.LastDistM = 0.f;
				Cursor.LastSmear = DriftSmear;
				Cursor.LastSampleTimeS = SimTimeS;
			}
			continue;
		}

		// Active cursor: check step distance (tightens on drifts/low-speed burnouts, widens for mid rivals).
		const float TargetStepCm = bMidRival
			? RivalStepDistCm
			: ((W.DriftIntensity > 0.25f || (W.BurnoutIntensity > 0.25f && FMath::Abs(W.RoadSpeedMps) < 12.f))
				? TightStepDistCm
				: NormalStepDistCm);

		const FVector Delta = Center - Cursor.LastCenter;
		const double DistCm = Delta.Size();

		if (DistCm >= double(TargetStepCm))
		{
			const FVector TravelDir = (Delta - Normal * (Delta | Normal)).GetSafeNormal(1e-4, LongAxis);
			const FVector SideAxis = (Normal ^ TravelDir).GetSafeNormal(1e-4, FVector::RightVector);
			const FVector CurrLeft = Center - SideAxis * HalfW;
			const FVector CurrRight = Center + SideAxis * HalfW;
			const float NextDistM = Cursor.LastDistM + float(DistCm) * 0.01f;

			EmitQuad(Cursor.LastLeft, Cursor.LastRight, CurrRight, CurrLeft,
				Normal, Cursor.LastDistM, NextDistM, Cursor.LastSmear, DriftSmear,
				Cursor.LastColor, VertexColor);

			Cursor.LastCenter = Center;
			Cursor.LastLeft = CurrLeft;
			Cursor.LastRight = CurrRight;
			Cursor.LastNormal = Normal;
			Cursor.LastColor = VertexColor;
			Cursor.LastDistM = NextDistM;
			Cursor.LastSmear = DriftSmear;
			Cursor.LastSampleTimeS = SimTimeS;
		}
		else if (bStandstillBurnout && (SimTimeS - Cursor.LastStandstillPadTimeS >= double(StandstillPadPeriodS)))
		{
			// Refresh stationary rubber pad darkness as T_flash heats up during sustained 0 km/h burnout.
			const FVector PadStart = Center - LongAxis * StandstillPadHalfCm;
			const FVector PadEnd = Center + LongAxis * StandstillPadHalfCm;
			const FVector PadSide = (Normal ^ LongAxis).GetSafeNormal(1e-4, FVector::RightVector);
			const FVector P0 = PadStart - PadSide * HalfW;
			const FVector P1 = PadStart + PadSide * HalfW;
			const FVector P2 = PadEnd + PadSide * HalfW;
			const FVector P3 = PadEnd - PadSide * HalfW;

			EmitQuad(P0, P1, P2, P3, Normal, 0.f, StandstillPadHalfCm * 0.02f, DriftSmear, DriftSmear, VertexColor, VertexColor);
			Cursor.LastStandstillPadTimeS = SimTimeS;
			Cursor.LastSampleTimeS = SimTimeS;
		}
		else
		{
			Cursor.LastSampleTimeS = SimTimeS;
		}
	}
}

void FTourSkidmarkRibbonPool::CommitToMesh(UTourVfxQuadMeshComponent* Mesh, UMaterialInstanceDynamic* MID, bool bVisible)
{
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		return;
	}

	if (MID)
	{
		MID->SetScalarParameterValue(TEXT("RingHeadSerial"), static_cast<float>(TotalQuadsEmitted));
		MID->SetScalarParameterValue(TEXT("RingCapacity"), static_cast<float>(ActiveQuadBudget));
		MID->SetScalarParameterValue(TEXT("RingFadeQuads"), static_cast<float>(FMath::Min(SkidFadeQuads, ActiveQuadBudget / 2)));
	}

	LastUploadedSectionCount = 0;
	VisibleSectionCount = 0;

	for (int32 SecIdx = 0; SecIdx < SkidNumGpuSections; ++SecIdx)
	{
		FSectionBuffers& Sec = Sections[SecIdx];
		const bool bWantVisible = bVisible && Sec.bHasGeometry;

		if (Mesh)
		{
			if (!Sec.bSectionCreated && Sec.bHasGeometry)
			{
				Mesh->CreateMeshSection_LinearColor(
					SecIdx,
					Sec.Vertices,
					Sec.Indices,
					Sec.Normals,
					Sec.UV0,
					Sec.UV1,
					Sec.Colors,
					true);
				if (MID)
				{
					Mesh->SetMaterial(SecIdx, MID);
				}
				Sec.bSectionCreated = true;
				Sec.bDirty = false;
				Sec.bVisible = true;
				++LastUploadedSectionCount;
			}
			else if (Sec.bSectionCreated && Sec.bDirty)
			{
				Mesh->UpdateMeshSection_LinearColor(
					SecIdx,
					Sec.Vertices,
					Sec.Normals,
					Sec.UV0,
					Sec.UV1,
					Sec.Colors,
					true);
				Sec.bDirty = false;
				++LastUploadedSectionCount;
			}

			if (Sec.bSectionCreated && Sec.bVisible != bWantVisible)
			{
				Mesh->SetMeshSectionVisible(SecIdx, bWantVisible);
				Sec.bVisible = bWantVisible;
			}
		}
		else
		{
			if (Sec.bDirty)
			{
				Sec.bDirty = false;
				++LastUploadedSectionCount;
			}
			Sec.bVisible = bWantVisible;
		}

		if (Sec.bVisible)
		{
			++VisibleSectionCount;
		}
	}

	for (bool& bD : ChunkDirty)
	{
		bD = false;
	}
}

int32 FTourSkidmarkRibbonPool::GetDirtyChunkCount() const
{
	int32 Count = 0;
	for (bool bD : ChunkDirty)
	{
		if (bD) ++Count;
	}
	return Count;
}

uint64 FTourSkidmarkRibbonPool::GetAllocatedBytes() const
{
	uint64 Bytes = 0;
	for (const FSectionBuffers& Sec : Sections)
	{
		Bytes += Sec.Vertices.GetAllocatedSize();
		Bytes += Sec.Indices.GetAllocatedSize();
		Bytes += Sec.Normals.GetAllocatedSize();
		Bytes += Sec.UV0.GetAllocatedSize();
		Bytes += Sec.UV1.GetAllocatedSize();
		Bytes += Sec.Colors.GetAllocatedSize();
	}
	return Bytes;
}

bool FTourSkidmarkRibbonPool::HasFiniteVertices() const
{
	for (const FSectionBuffers& Sec : Sections)
	{
		for (const FVector& V : Sec.Vertices)
		{
			if (!TourTireEffects::IsFiniteVec(V))
			{
				return false;
			}
		}
	}
	return true;
}

double FTourSkidmarkRibbonPool::GetMaxQuadEdgeLengthCm() const
{
	double MaxEdge = 0.0;
	for (const FSectionBuffers& Sec : Sections)
	{
		const int32 NumQuads = Sec.Vertices.Num() / 4;
		for (int32 Q = 0; Q < NumQuads; ++Q)
		{
			const int32 B = Q * 4;
			if (Sec.Colors[B].A <= 0.f && Sec.Colors[B + 2].A <= 0.f)
			{
				continue;
			}
			MaxEdge = FMath::Max(MaxEdge, FVector::Dist(Sec.Vertices[B + 0], Sec.Vertices[B + 1]));
			MaxEdge = FMath::Max(MaxEdge, FVector::Dist(Sec.Vertices[B + 1], Sec.Vertices[B + 2]));
			MaxEdge = FMath::Max(MaxEdge, FVector::Dist(Sec.Vertices[B + 2], Sec.Vertices[B + 3]));
			MaxEdge = FMath::Max(MaxEdge, FVector::Dist(Sec.Vertices[B + 3], Sec.Vertices[B + 0]));
		}
	}
	return MaxEdge;
}

float FTourSkidmarkRibbonPool::GetMaxActiveQuadAlpha() const
{
	float MaxAlpha = 0.f;
	for (const FSectionBuffers& Sec : Sections)
	{
		for (const FLinearColor& C : Sec.Colors)
		{
			if (C.A > MaxAlpha)
			{
				MaxAlpha = C.A;
			}
		}
	}
	return MaxAlpha;
}

// ============================================================================
// FTourSmokePlumePool
// ============================================================================

void FTourSmokePlumePool::Initialize()
{
	using namespace TourTireEffects::Constants;
	if (bInitialized)
	{
		Reset();
		return;
	}

	const int32 NumVerts = MaxSmokePuffs * 4;
	const int32 NumIndices = MaxSmokePuffs * 6;

	Vertices.SetNumZeroed(NumVerts);
	Normals.Init(FVector::UpVector, NumVerts);
	UV0.SetNumUninitialized(NumVerts);
	UV1.SetNumZeroed(NumVerts);
	Colors.Init(FLinearColor(0.32f, 0.35f, 0.40f, 0.f), NumVerts);
	Indices.SetNumUninitialized(NumIndices);

	for (int32 P = 0; P < MaxSmokePuffs; ++P)
	{
		const int32 BaseV = P * 4;
		const int32 BaseI = P * 6;
		UV0[BaseV + 0] = FVector2D(0.0, 0.0);
		UV0[BaseV + 1] = FVector2D(1.0, 0.0);
		UV0[BaseV + 2] = FVector2D(1.0, 1.0);
		UV0[BaseV + 3] = FVector2D(0.0, 1.0);

		Indices[BaseI + 0] = BaseV + 0;
		Indices[BaseI + 1] = BaseV + 1;
		Indices[BaseI + 2] = BaseV + 2;
		Indices[BaseI + 3] = BaseV + 0;
		Indices[BaseI + 4] = BaseV + 2;
		Indices[BaseI + 5] = BaseV + 3;
	}

	bInitialized = true;
	bSectionCreated = false;
	bMeshSectionVisible = false;
	ActivePuffBudget = MaxSmokePuffs;
	ActivePuffCount = 0;
	DensePuffCount = 0;
	TotalPuffsSpawned = 0;
	SimTimeS = 0.0;
	LastSpawnedRubberPeakAlpha = 0.f;
	LastSpawnedRubberBaseRgb = FLinearColor(0.32f, 0.35f, 0.40f, 1.f);
	for (uint64& C : SpawnedByKind) { C = 0; }
	for (FPuff& Puff : Puffs) { Puff = FPuff{}; }
	for (int32 I = 0; I < MaxTrackedCars; ++I)
	{
		CarSlots[I] = FCarEmitterSlot{};
		for (int32 W = 0; W < WheelsPerCar; ++W)
		{
			CarSlots[I].Wheels[W].RngState = 0x9E3779B9u ^ uint32((I * 31 + W * 7 + 1) * 2654435761u);
		}
	}
}

void FTourSmokePlumePool::Reset()
{
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		Initialize();
		return;
	}

	ActivePuffCount = 0;
	DensePuffCount = 0;
	TotalPuffsSpawned = 0;
	SimTimeS = 0.0;
	LastSpawnedRubberPeakAlpha = 0.f;
	LastSpawnedRubberBaseRgb = FLinearColor(0.32f, 0.35f, 0.40f, 1.f);
	for (uint64& C : SpawnedByKind) { C = 0; }
	for (FPuff& Puff : Puffs) { Puff = FPuff{}; }
	for (int32 I = 0; I < MaxTrackedCars; ++I)
	{
		CarSlots[I] = FCarEmitterSlot{};
		for (int32 W = 0; W < WheelsPerCar; ++W)
		{
			CarSlots[I].Wheels[W].RngState = 0x9E3779B9u ^ uint32((I * 31 + W * 7 + 1) * 2654435761u);
		}
	}
	for (int32 I = 0; I < Vertices.Num(); ++I)
	{
		Vertices[I] = FVector::ZeroVector;
		Colors[I].A = 0.f;
	}
}

void FTourSmokePlumePool::SetActivePuffBudget(int32 PuffBudget)
{
	using namespace TourTireEffects::Constants;
	ActivePuffBudget = FMath::Clamp(PuffBudget, 32, MaxSmokePuffs);
	for (int32 I = ActivePuffBudget; I < DensePuffCount; ++I)
	{
		Puffs[I].bAlive = false;
	}
	DensePuffCount = FMath::Min(DensePuffCount, ActivePuffBudget);
}

float FTourSmokePlumePool::NextRand01(uint32& State)
{
	uint32 X = State ? State : 0x6D2B79F5u;
	X ^= X << 13;
	X ^= X >> 17;
	X ^= X << 5;
	State = X;
	return float(X & 0x00FFFFFFu) / float(0x01000000u);
}

int32 FTourSmokePlumePool::FindOrAllocateCarSlot(uint32 CarId)
{
	using namespace TourTireEffects::Constants;
	int32 FreeIdx = INDEX_NONE;
	int32 OldestIdx = 0;
	double OldestTime = CarSlots[0].LastSeenTimeS;

	for (int32 I = 0; I < MaxTrackedCars; ++I)
	{
		if (CarSlots[I].bUsed && CarSlots[I].CarId == CarId)
		{
			CarSlots[I].LastSeenTimeS = SimTimeS;
			return I;
		}
		if (!CarSlots[I].bUsed && FreeIdx == INDEX_NONE)
		{
			FreeIdx = I;
		}
		if (CarSlots[I].LastSeenTimeS < OldestTime)
		{
			OldestTime = CarSlots[I].LastSeenTimeS;
			OldestIdx = I;
		}
	}

	const int32 Target = (FreeIdx != INDEX_NONE) ? FreeIdx : OldestIdx;
	CarSlots[Target] = FCarEmitterSlot{};
	CarSlots[Target].bUsed = true;
	CarSlots[Target].CarId = CarId;
	CarSlots[Target].LastSeenTimeS = SimTimeS;
	for (int32 W = 0; W < WheelsPerCar; ++W)
	{
		CarSlots[Target].Wheels[W].RngState = 0x9E3779B9u ^ uint32((Target * 31 + W * 7 + CarId + 1) * 2654435761u);
	}
	return Target;
}

int32 FTourSmokePlumePool::AcquirePuffSlot(uint32 CarId, bool bIsFocusCar)
{
	using namespace TourTireEffects::Constants;
	const int32 Budget = ActivePuffBudget;
	const int32 ScanLimit = FMath::Min(DensePuffCount, Budget);

	// Enforce per-car puff quota over the densely compacted active prefix [0 .. ScanLimit).
	int32 CarAliveCount = 0;
	int32 OldestSameCarIdx = INDEX_NONE;
	float OldestSameCarAgeNorm = -1.f;

	for (int32 I = 0; I < ScanLimit; ++I)
	{
		if (Puffs[I].bAlive && Puffs[I].OwnerCarId == CarId)
		{
			++CarAliveCount;
			const float AgeNorm = Puffs[I].AgeS / FMath::Max(Puffs[I].LifetimeS, 0.05f);
			if (AgeNorm > OldestSameCarAgeNorm)
			{
				OldestSameCarAgeNorm = AgeNorm;
				OldestSameCarIdx = I;
			}
		}
	}

	const int32 CarQuota = bIsFocusCar
		? FMath::Min(FocusCarPuffBudget, Budget)
		: FMath::Min(RivalPerCarPuffBudget, FMath::Max(8, Budget / 4));
	if (CarAliveCount >= CarQuota && OldestSameCarIdx != INDEX_NONE)
	{
		return OldestSameCarIdx;
	}

	// O(1) append to dense active prefix when below budget.
	if (DensePuffCount < Budget)
	{
		return DensePuffCount++;
	}

	// Pool full: recycle the oldest puff (preferring rival puffs if the focus car needs a slot).
	int32 BestIdx = INDEX_NONE;
	float BestScore = -1.f;
	for (int32 I = 0; I < Budget; ++I)
	{
		const float AgeNorm = Puffs[I].AgeS / FMath::Max(Puffs[I].LifetimeS, 0.05f);
		const float PriorityBonus = (bIsFocusCar && !Puffs[I].bOwnerIsFocus) ? 1.0f : 0.f;
		const float Score = AgeNorm + PriorityBonus;
		if (Score > BestScore)
		{
			BestScore = Score;
			BestIdx = I;
		}
	}
	return (BestIdx != INDEX_NONE) ? BestIdx : 0;
}

void FTourSmokePlumePool::StepCar(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
	bool bIsFocusCar, float DistanceToCameraCm, float DeltaSeconds)
{
	using namespace TourTireEffects;
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		Initialize();
	}

	// Strict < 60 m rival LOD cull: rivals at >= 60 m spawn 0 puffs!
	if (!bIsFocusCar && DistanceToCameraCm >= RivalCullDistCm)
	{
		return;
	}

	const float SafeDt = FMath::Clamp(DeltaSeconds, 0.f, 0.25f);
	if (SafeDt <= 0.f)
	{
		return;
	}

	const int32 SlotIdx = FindOrAllocateCarSlot(CarId);
	FCarEmitterSlot& Car = CarSlots[SlotIdx];

	// Distance-based rate attenuation for rivals within [20 m, 60 m).
	float RivalRateScale = 1.0f;
	if (!bIsFocusCar)
	{
		const float DistT = FMath::Clamp((DistanceToCameraCm - 2000.f) / (RivalCullDistCm - 2000.f), 0.f, 1.f);
		RivalRateScale = FMath::Lerp(0.80f, 0.30f, DistT);
	}

	for (int32 Corner = 0; Corner < WheelsPerCar; ++Corner)
	{
		const TourSlip::FWheelSlipVfxAudioState& W = Wheels[Corner];
		FWheelEmitter& Em = Car.Wheels[Corner];
		Em.CooldownS = FMath::Max(0.f, Em.CooldownS - SafeDt);

		const FVector RawPos(W.ContactPointCm);
		const FVector RawNorm(W.ContactNormal);
		if (W.bSupported == 0 || W.FzN <= TourSlip::Constants::LoadGateOnsetN ||
			!IsFiniteVec(RawPos) || !IsFiniteVec(RawNorm))
		{
			Em.SpawnAccum = 0.f;
			Em.VfxHeatNorm = FMath::Max(0.f, Em.VfxHeatNorm - 0.85f * SafeDt);
			Em.LockupDurationS = 0.f;
			continue;
		}

		const bool bHardSurface = (W.SurfaceKind == TourSlip::ESurfaceKind::DryAsphalt ||
			W.SurfaceKind == TourSlip::ESurfaceKind::PavedRunoff ||
			W.SurfaceKind == TourSlip::ESurfaceKind::Kerb ||
			W.SurfaceKind == TourSlip::ESurfaceKind::WetAsphalt);

		// Option B (GT7 / Forza Balanced) per-wheel VFX thermal accumulator:
		// Driven primarily by physical SlipPowerW & VSlipTotalMps with a subtle T_flash assist,
		// giving SU7 Ultra (slow bulk T_flash alias), Huracan GT3 EVO2, and Porsche 992 GT3 R
		// identical, realistic smoke staging without touching frozen TourWheelSlipTelemetry.h.
		// Mild/moderate cornering struggles (DriftIntensity <= 0.52) keep DriftExcess == 0 -> 0 smoke!
		const float DriftExcess = bHardSurface
			? TourSlip::SmoothStep(DriftSmokeOnset, 0.95f, W.DriftIntensity)
			: 0.f;
		const float BurnoutExcess = bHardSurface
			? TourSlip::SmoothStep(BurnoutSmokeOnset, 0.90f, W.BurnoutIntensity)
			: 0.f;

		const float PowerNorm = TourSlip::SmoothStep(VfxHeatPowerOnsetW, VfxHeatPowerFullW, FMath::Max(0.f, W.SlipPowerW));
		const float SlipVelTotal = (W.VSlipTotalMps > 0.f)
			? W.VSlipTotalMps
			: FMath::Sqrt(W.VSlipLonMps * W.VSlipLonMps + W.VSlipLatMps * W.VSlipLatMps);
		const float SlipVelNorm = TourSlip::SmoothStep(VfxHeatVelOnsetMps, VfxHeatVelFullMps, SlipVelTotal);
		const float FlashBonus = TourSlip::SmoothStep(105.f, 155.f, W.T_flash);
		const float KinThermalDrive = FMath::Clamp(0.55f * PowerNorm + 0.35f * SlipVelNorm + 0.10f * FlashBonus, 0.f, 1.f);

		if (DriftExcess > 0.f || BurnoutExcess > 0.f)
		{
			const float DriftHeatRate = DriftExcess * (0.65f + 0.75f * KinThermalDrive);
			const float BurnoutHeatRate = BurnoutExcess * (0.72f + 0.62f * KinThermalDrive);
			const float HeatInRate = FMath::Max(DriftHeatRate, BurnoutHeatRate);
			Em.VfxHeatNorm = FMath::Clamp(Em.VfxHeatNorm + HeatInRate * SafeDt, 0.f, 1.f);
		}
		else
		{
			const float CoolRate = 0.55f + 0.025f * FMath::Abs(W.RoadSpeedMps);
			Em.VfxHeatNorm = FMath::Max(0.f, Em.VfxHeatNorm - CoolRate * SafeDt);
		}

		// Braking lockup instant hot-patch response (< 0.15 s), decoupled from slow drift heat.
		const float DiscreteLockDrive = (W.bLocked != 0 && FMath::Abs(W.RoadSpeedMps) > TourSlip::Constants::LockupRoadSpeedOnsetMps)
			? 0.85f
			: 0.f;
		const float LockupDrive = bHardSurface ? FMath::Max(W.LockupIntensity, DiscreteLockDrive) : 0.f;
		if (LockupDrive >= LockupSmokeOnset)
		{
			Em.LockupDurationS = FMath::Min(Em.LockupDurationS + SafeDt, 2.0f);
		}
		else
		{
			Em.LockupDurationS = FMath::Max(0.f, Em.LockupDurationS - SafeDt * 4.0f);
		}

		// Determine dominant physical plume kind & mode-decoupled emission rate.
		enum class ERubberSmokeMode : uint8 { None = 0, Lockup = 1, Drift = 2, Burnout = 3 };
		EPuffKind Kind = EPuffKind::None;
		ERubberSmokeMode RubberMode = ERubberSmokeMode::None;
		float SpawnRateHz = 0.f;
		float DominantIntensity = 0.f;

		const bool bLockupReady = (LockupDrive >= LockupSmokeOnset && Em.LockupDurationS >= LockupDebounceS);
		const float HeatRamp = TourSlip::SmoothStep(VfxHeatSmokeOnset, 1.0f, Em.VfxHeatNorm);
		const bool bThermalReady = (HeatRamp > 0.005f) && (BurnoutExcess > 0.f || DriftExcess > 0.f);

		if (W.SurfaceKind == TourSlip::ESurfaceKind::Gravel && W.GravelDustIntensity > DustActivateThresh)
		{
			// Immediate warm tan dust on gravel independent of rubber temperature.
			Kind = EPuffKind::GravelDust;
			DominantIntensity = W.GravelDustIntensity;
			SpawnRateHz = FMath::Lerp(0.f, MaxGravelSpawnRateHz, DominantIntensity);
		}
		else if (W.SurfaceKind == TourSlip::ESurfaceKind::Grass && W.GravelDustIntensity > DustActivateThresh)
		{
			Kind = EPuffKind::GrassMist;
			DominantIntensity = W.GravelDustIntensity;
			SpawnRateHz = FMath::Lerp(0.f, MaxGrassSpawnRateHz, DominantIntensity);
		}
		else if (bHardSurface && (bLockupReady || bThermalReady))
		{
			Kind = EPuffKind::RubberSmoke;
			if (bLockupReady && (!bThermalReady || LockupDrive >= FMath::Max(W.BurnoutIntensity, W.DriftIntensity)))
			{
				RubberMode = ERubberSmokeMode::Lockup;
				const float LockupRamp = TourSlip::SmoothStep(LockupSmokeOnset, 0.95f, LockupDrive);
				DominantIntensity = LockupRamp;
				SpawnRateHz = FMath::Lerp(10.f, 22.f, LockupRamp);
			}
			else if (BurnoutExcess >= DriftExcess)
			{
				RubberMode = ERubberSmokeMode::Burnout;
				const float BurnoutSignal = FMath::Clamp(HeatRamp * (0.40f + 0.60f * BurnoutExcess), 0.f, 1.f);
				DominantIntensity = BurnoutSignal;
				SpawnRateHz = FMath::Lerp(4.0f, MaxRubberSpawnRateHz, BurnoutSignal);
			}
			else
			{
				RubberMode = ERubberSmokeMode::Drift;
				const float DriftSignal = FMath::Clamp(HeatRamp * (0.45f + 0.55f * DriftExcess), 0.f, 1.f);
				DominantIntensity = DriftSignal;
				SpawnRateHz = FMath::Lerp(3.5f, 20.0f, DriftSignal);
			}
		}
		else if (!bSuppressLegacyWetSpray && W.SurfaceKind == TourSlip::ESurfaceKind::WetAsphalt && W.WetSprayIntensity > SprayActivateThresh)
		{
			Kind = EPuffKind::WetSpray;
			DominantIntensity = W.WetSprayIntensity;
			SpawnRateHz = FMath::Lerp(0.f, MaxWetSprayRateHz, DominantIntensity);
		}

		if (Kind == EPuffKind::None || SpawnRateHz <= 0.01f)
		{
			Em.SpawnAccum = 0.f;
			continue;
		}

		Em.SpawnAccum = FMath::Min(Em.SpawnAccum + SpawnRateHz * RivalRateScale * SafeDt, 3.0f);
		if (Em.SpawnAccum < 1.0f || Em.CooldownS > 0.f)
		{
			continue;
		}

		const FVector Normal = RawNorm.GetSafeNormal(1e-4, FVector::UpVector);
		FVector LongAxis(W.WheelLongAxis);
		if (!IsFiniteVec(LongAxis))
		{
			LongAxis = FVector::ForwardVector;
		}
		LongAxis = (LongAxis - Normal * (LongAxis | Normal)).GetSafeNormal(1e-4, FVector::ForwardVector);
		const FVector SideAxis = (Normal ^ LongAxis).GetSafeNormal(1e-4, FVector::RightVector);

		// Spawn tightly behind the rear of the contact patch so puffs hug the low tire wake.
		const FVector SpawnOrigin = RawPos - LongAxis * 16.0 + Normal * 9.0;

		// Enforce spatial separation at speed to prevent high-speed overdraw stacking.
		if (Em.bHasLastSpawn && FMath::Abs(W.RoadSpeedMps) > 8.0f)
		{
			if (FVector::DistSquared(SpawnOrigin, Em.LastSpawnPosCm) < FMath::Square(double(MinPuffSpacingCm)))
			{
				continue;
			}
		}

		// Spawn 1 puff per wheel per frame max (strict 4K overdraw cap).
		Em.SpawnAccum -= 1.0f;
		Em.CooldownS = MinPuffCooldownS;
		Em.LastSpawnPosCm = SpawnOrigin;
		Em.bHasLastSpawn = true;

		const int32 PuffIdx = AcquirePuffSlot(CarId, bIsFocusCar);
		FPuff& Puff = Puffs[PuffIdx];

		const float R0 = NextRand01(Em.RngState);
		const float R1 = NextRand01(Em.RngState);
		const float R2 = NextRand01(Em.RngState);
		const float R3 = NextRand01(Em.RngState);

		const FVector Jitter = SideAxis * ((R0 - 0.5f) * 12.f) + LongAxis * ((R1 - 0.5f) * 8.f) + Normal * (R2 * 6.f);

		FVector HubVelCmS = FVector::ZeroVector;
		const FVector RawVel(W.WheelVelWorldMps);
		if (IsFiniteVec(RawVel))
		{
			HubVelCmS = RawVel * 100.0;
		}
		const float RearJetCmS = FMath::Clamp(0.16f * W.VSlipLonMps, -4.0f, 7.5f) * 100.f;
		const float LatCurlCmS = (R0 - 0.5f) * 75.f - FMath::Clamp(W.VSlipLatMps, -6.f, 6.f) * 16.f;

		Puff.bAlive = true;
		Puff.OwnerCarId = CarId;
		Puff.bOwnerIsFocus = bIsFocusCar;
		Puff.Kind = Kind;
		Puff.PosCm = SpawnOrigin + Jitter;
		Puff.AgeS = 0.f;
		Puff.SeedPhase = R3;
		Puff.RotationRad = R1 * UE_TWO_PI;
		Puff.SpinRateRadS = (R2 - 0.5f) * 1.4f;

		if (Kind == EPuffKind::RubberSmoke)
		{
			if (RubberMode == ERubberSmokeMode::Lockup)
			{
				// Compact, crisp stationary-patch lockup puff hugging the wheel wake (zero giant snowballs).
				const float UpDraftCmS = FMath::Lerp(22.f, 44.f, DominantIntensity) + R2 * 16.f;
				Puff.VelCmS = HubVelCmS * 0.24 - LongAxis * (RearJetCmS * 0.5f) + Normal * UpDraftCmS + SideAxis * (LatCurlCmS * 0.65f);
				Puff.StartRadiusCm = 14.f + R0 * 4.f;
				Puff.EndRadiusCm = FMath::Lerp(58.f, 92.f, DominantIntensity);
				Puff.LifetimeS = FMath::Lerp(0.40f, 0.68f, 0.50f * DominantIntensity + 0.50f * R1);
				Puff.BuoyancyCmS2 = 20.f;
				Puff.BaseRgb = FLinearColor(0.30f, 0.33f, 0.38f, 1.f);
				Puff.PeakAlpha = FMath::Lerp(0.06f, 0.28f, DominantIntensity);
			}
			else if (RubberMode == ERubberSmokeMode::Burnout)
			{
				// Rich, rising, velocity-swept standing burnout smoke — cool bluish-grey & smooth 0.04 -> 0.38 onset.
				const float UpDraftCmS = FMath::Lerp(40.f, 92.f, DominantIntensity) + R2 * 26.f;
				Puff.VelCmS = HubVelCmS * 0.26 - LongAxis * RearJetCmS + Normal * UpDraftCmS + SideAxis * LatCurlCmS;
				Puff.StartRadiusCm = 18.f + R0 * 6.f;
				Puff.EndRadiusCm = FMath::Lerp(92.f, 158.f, DominantIntensity);
				Puff.LifetimeS = FMath::Lerp(0.85f, 1.55f, 0.55f * DominantIntensity + 0.45f * R1);
				Puff.BuoyancyCmS2 = FMath::Lerp(30.f, 68.f, DominantIntensity);
				Puff.BaseRgb = FMath::Lerp(FLinearColor(0.31f, 0.35f, 0.41f, 1.f), FLinearColor(0.37f, 0.40f, 0.46f, 1.f), DominantIntensity);
				Puff.PeakAlpha = FMath::Lerp(0.04f, MaxRubberPeakAlpha, DominantIntensity);
			}
			else // ERubberSmokeMode::Drift
			{
				// Sustained high-angle drift: translucent wispy low-wake cool bluish-grey smoke (0.03 -> 0.34).
				const float UpDraftCmS = FMath::Lerp(26.f, 64.f, DominantIntensity) + R2 * 20.f;
				Puff.VelCmS = HubVelCmS * 0.26 - LongAxis * (RearJetCmS * 0.75f) + Normal * UpDraftCmS + SideAxis * LatCurlCmS;
				Puff.StartRadiusCm = 16.f + R0 * 5.f;
				Puff.EndRadiusCm = FMath::Lerp(72.f, 134.f, DominantIntensity);
				Puff.LifetimeS = FMath::Lerp(0.65f, 1.25f, 0.55f * DominantIntensity + 0.45f * R1);
				Puff.BuoyancyCmS2 = FMath::Lerp(18.f, 44.f, DominantIntensity);
				Puff.BaseRgb = FMath::Lerp(FLinearColor(0.30f, 0.33f, 0.39f, 1.f), FLinearColor(0.35f, 0.38f, 0.44f, 1.f), DominantIntensity);
				Puff.PeakAlpha = FMath::Lerp(0.03f, 0.34f, DominantIntensity);
			}

			if (!bIsFocusCar)
			{
				Puff.PeakAlpha *= RivalPeakAlphaScale;
				Puff.EndRadiusCm = FMath::Min(Puff.EndRadiusCm, RivalMaxRubberEndRadiusCm);
				Puff.StartRadiusCm = FMath::Min(Puff.StartRadiusCm, Puff.EndRadiusCm * 0.5f);
			}
			LastSpawnedRubberPeakAlpha = Puff.PeakAlpha;
			LastSpawnedRubberBaseRgb = Puff.BaseRgb;
		}
		else if (Kind == EPuffKind::GravelDust)
		{
			const float UpDraftCmS = FMath::Lerp(60.f, 130.f, DominantIntensity) + R2 * 40.f;
			Puff.VelCmS = HubVelCmS * 0.32 - LongAxis * (RearJetCmS * 0.85f) + Normal * UpDraftCmS + SideAxis * LatCurlCmS;
			Puff.StartRadiusCm = 26.f + R0 * 7.f;
			Puff.EndRadiusCm = FMath::Lerp(125.f, 180.f, DominantIntensity);
			Puff.LifetimeS = FMath::Lerp(0.75f, 1.25f, R1);
			Puff.BuoyancyCmS2 = -38.f; // Heavy gravel dust settles downward
			Puff.BaseRgb = FLinearColor(0.56f, 0.49f, 0.38f, 1.f);
			Puff.PeakAlpha = FMath::Lerp(0.22f, 0.40f, DominantIntensity);
			if (!bIsFocusCar)
			{
				Puff.PeakAlpha *= RivalPeakAlphaScale;
				Puff.EndRadiusCm = FMath::Min(Puff.EndRadiusCm, RivalMaxGravelEndRadiusCm);
				Puff.StartRadiusCm = FMath::Min(Puff.StartRadiusCm, Puff.EndRadiusCm * 0.5f);
			}
		}
		else if (Kind == EPuffKind::GrassMist)
		{
			const float UpDraftCmS = 46.f + R2 * 32.f;
			Puff.VelCmS = HubVelCmS * 0.25 - LongAxis * (RearJetCmS * 0.5f) + Normal * UpDraftCmS + SideAxis * LatCurlCmS;
			Puff.StartRadiusCm = 20.f + R0 * 5.f;
			Puff.EndRadiusCm = FMath::Lerp(88.f, 122.f, DominantIntensity);
			Puff.LifetimeS = FMath::Lerp(0.55f, 0.85f, R1);
			Puff.BuoyancyCmS2 = 10.f;
			Puff.BaseRgb = FLinearColor(0.32f, 0.35f, 0.24f, 1.f);
			Puff.PeakAlpha = FMath::Lerp(0.10f, 0.18f, DominantIntensity);
			if (!bIsFocusCar)
			{
				Puff.PeakAlpha *= RivalPeakAlphaScale;
				Puff.EndRadiusCm = FMath::Min(Puff.EndRadiusCm, RivalMaxGravelEndRadiusCm);
				Puff.StartRadiusCm = FMath::Min(Puff.StartRadiusCm, Puff.EndRadiusCm * 0.5f);
			}
		}
		else // EPuffKind::WetSpray
		{
			const float UpDraftCmS = FMath::Lerp(50.f, 110.f, DominantIntensity);
			Puff.VelCmS = HubVelCmS * 0.35 - LongAxis * (RearJetCmS * 0.6f) + Normal * UpDraftCmS + SideAxis * LatCurlCmS;
			Puff.StartRadiusCm = 18.f + R0 * 5.f;
			Puff.EndRadiusCm = FMath::Lerp(95.f, 138.f, DominantIntensity);
			Puff.LifetimeS = FMath::Lerp(0.45f, 0.80f, R1);
			Puff.BuoyancyCmS2 = 14.f;
			Puff.BaseRgb = FLinearColor(0.50f, 0.54f, 0.60f, 1.f);
			Puff.PeakAlpha = FMath::Lerp(0.12f, 0.22f, DominantIntensity);
			if (!bIsFocusCar)
			{
				Puff.PeakAlpha *= RivalPeakAlphaScale;
			}
		}

		++TotalPuffsSpawned;
		const int32 KindIdx = static_cast<int32>(Kind);
		if (KindIdx >= 0 && KindIdx < 5)
		{
			++SpawnedByKind[KindIdx];
		}
	}
}

void FTourSmokePlumePool::StepSimulationAndCommit(UTourVfxQuadMeshComponent* Mesh, const FVector& CameraPosCm,
	const FRotator& CameraRot, float DeltaSeconds, bool bVisible)
{
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		return;
	}

	const float SafeDt = FMath::Clamp(DeltaSeconds, 0.f, 0.25f);
	SimTimeS += SafeDt;
	const float DragDecay = (SafeDt > 0.f) ? FMath::Exp(-SafeDt / PuffWakeDragTauS) : 1.f;

	// Camera billboard basis (safe fallback in headless -NullRHI).
	const FRotationMatrix CamMat(CameraRot);
	FVector CamRight = CamMat.GetScaledAxis(EAxis::Y).GetSafeNormal(1e-4, FVector::RightVector);
	FVector CamUp = CamMat.GetScaledAxis(EAxis::Z).GetSafeNormal(1e-4, FVector::UpVector);
	FVector CamForward = CamMat.GetScaledAxis(EAxis::X).GetSafeNormal(1e-4, FVector::ForwardVector);
	const FVector SafeCamPos = TourTireEffects::IsFiniteVec(CameraPosCm) ? CameraPosCm : FVector::ZeroVector;

	// First pass: advance alive puffs and stably compact active slots into [0 .. WriteIdx).
	const int32 PrevDenseCount = FMath::Clamp(DensePuffCount, 0, MaxSmokePuffs);
	int32 WriteIdx = 0;
	for (int32 I = 0; I < PrevDenseCount; ++I)
	{
		FPuff& Puff = Puffs[I];
		if (!Puff.bAlive)
		{
			continue;
		}
		Puff.AgeS += SafeDt;
		if (Puff.AgeS >= Puff.LifetimeS || WriteIdx >= ActivePuffBudget)
		{
			Puff.bAlive = false;
			continue;
		}

		Puff.VelCmS *= DragDecay;
		Puff.VelCmS.Z += Puff.BuoyancyCmS2 * SafeDt;
		Puff.PosCm += Puff.VelCmS * SafeDt;
		Puff.RotationRad += Puff.SpinRateRadS * SafeDt;

		if (!TourTireEffects::IsFiniteVec(Puff.PosCm))
		{
			Puff.bAlive = false;
			continue;
		}

		if (WriteIdx != I)
		{
			Puffs[WriteIdx] = Puff;
		}
		++WriteIdx;
	}
	for (int32 I = WriteIdx; I < PrevDenseCount; ++I)
	{
		Puffs[I].bAlive = false;
	}
	DensePuffCount = WriteIdx;
	ActivePuffCount = WriteIdx;

	const bool bWantVisible = bVisible && (ActivePuffCount > 0);
	if (bWantVisible)
	{
		const bool bWriteNormals = !bSectionCreated || (Mesh && !Mesh->IsUnlitCompactVertexUpdate());
		const FVector BillNormal = -CamForward;
		// Second pass: write densely compacted active billboard quads [0 .. ActivePuffCount) in-place (0 dead holes).
		for (int32 I = 0; I < ActivePuffCount; ++I)
		{
			const int32 BaseV = I * 4;
			const FPuff& Puff = Puffs[I];

			const float U = FMath::Clamp(Puff.AgeS / FMath::Max(Puff.LifetimeS, 0.05f), 0.f, 1.f);
			// Smooth expansion curve (rapid initial puff growth, tapering off as it drifts).
			const float ExpandT = 1.f - FMath::Pow(1.f - U, 1.75f);
			float RadiusCm = FMath::Lerp(Puff.StartRadiusCm, Puff.EndRadiusCm, ExpandT);

			// Screen-space fill-rate clamp: keeps 4K overdraw strictly bounded in close chase views.
			const double DistToCamCm = FVector::Dist(Puff.PosCm, SafeCamPos);
			if (DistToCamCm > 50.0)
			{
				RadiusCm = FMath::Min(RadiusCm, float(DistToCamCm) * MaxScreenRadiusRatio);
			}

			// Smooth alpha envelope: fast ease-in (first 14%), soft cubic-like ease-out (last 65%).
			const float FadeIn = TourSlip::SmoothStep(0.f, 0.14f, U);
			const float FadeOut = (U <= 0.35f) ? 1.f : FMath::Pow(FMath::Clamp((1.f - U) / 0.65f, 0.f, 1.f), 2.2f);
			const float Alpha = FMath::Clamp(Puff.PeakAlpha * FadeIn * FadeOut, 0.f, MaxPuffCompositeAlpha);

			const float CosR = FMath::Cos(Puff.RotationRad);
			const float SinR = FMath::Sin(Puff.RotationRad);
			const FVector RVec = (CamRight * CosR + CamUp * SinR) * RadiusCm;
			const FVector UVec = (-CamRight * SinR + CamUp * CosR) * RadiusCm;

			Vertices[BaseV + 0] = Puff.PosCm - RVec - UVec;
			Vertices[BaseV + 1] = Puff.PosCm + RVec - UVec;
			Vertices[BaseV + 2] = Puff.PosCm + RVec + UVec;
			Vertices[BaseV + 3] = Puff.PosCm - RVec + UVec;

			if (bWriteNormals)
			{
				Normals[BaseV + 0] = BillNormal;
				Normals[BaseV + 1] = BillNormal;
				Normals[BaseV + 2] = BillNormal;
				Normals[BaseV + 3] = BillNormal;
			}

			const FVector2D PuffMeta(Puff.SeedPhase, U);
			UV1[BaseV + 0] = PuffMeta;
			UV1[BaseV + 1] = PuffMeta;
			UV1[BaseV + 2] = PuffMeta;
			UV1[BaseV + 3] = PuffMeta;

			FLinearColor C = Puff.BaseRgb;
			C.A = Alpha;
			Colors[BaseV + 0] = C;
			Colors[BaseV + 1] = C;
			Colors[BaseV + 2] = C;
			Colors[BaseV + 3] = C;
		}
	}

	if (Mesh)
	{
		if (bWantVisible)
		{
			if (!bSectionCreated)
			{
				Mesh->CreateMeshSection_LinearColor(
					0,
					Vertices,
					Indices,
					Normals,
					UV0,
					UV1,
					Colors,
					true,
					ActivePuffCount);
				bSectionCreated = true;
				bMeshSectionVisible = true;
			}
			else
			{
				Mesh->UpdateMeshSection_LinearColor(
					0,
					Vertices,
					Normals,
					UV0,
					UV1,
					Colors,
					true,
					ActivePuffCount);
				if (!bMeshSectionVisible)
				{
					Mesh->SetMeshSectionVisible(0, true);
					bMeshSectionVisible = true;
				}
			}
		}
		else if (bSectionCreated && bMeshSectionVisible)
		{
			Mesh->SetMeshSectionVisible(0, false);
			bMeshSectionVisible = false;
		}
	}
	else
	{
		bMeshSectionVisible = bWantVisible;
	}
}

int32 FTourSmokePlumePool::GetActivePuffCountByKind(TourTireEffects::EPuffKind Kind) const
{
	int32 Count = 0;
	for (const FPuff& P : Puffs)
	{
		if (P.bAlive && P.Kind == Kind)
		{
			++Count;
		}
	}
	return Count;
}

uint64 FTourSmokePlumePool::GetTotalPuffsSpawnedByKind(TourTireEffects::EPuffKind Kind) const
{
	const int32 Idx = static_cast<int32>(Kind);
	return (Idx >= 0 && Idx < 5) ? SpawnedByKind[Idx] : 0;
}

uint64 FTourSmokePlumePool::GetAllocatedBytes() const
{
	return Vertices.GetAllocatedSize() + Indices.GetAllocatedSize() + Normals.GetAllocatedSize()
		+ UV0.GetAllocatedSize() + UV1.GetAllocatedSize() + Colors.GetAllocatedSize();
}

bool FTourSmokePlumePool::HasFiniteVertices() const
{
	for (const FVector& V : Vertices)
	{
		if (!TourTireEffects::IsFiniteVec(V))
		{
			return false;
		}
	}
	return true;
}

float FTourSmokePlumePool::GetWheelVfxHeat(uint32 CarId, int32 Corner) const
{
	using namespace TourTireEffects::Constants;
	if (Corner < 0 || Corner >= WheelsPerCar)
	{
		return 0.f;
	}
	for (int32 I = 0; I < MaxTrackedCars; ++I)
	{
		if (CarSlots[I].bUsed && CarSlots[I].CarId == CarId)
		{
			return CarSlots[I].Wheels[Corner].VfxHeatNorm;
		}
	}
	return 0.f;
}

float FTourSmokePlumePool::GetMaxActiveRubberPeakAlpha() const
{
	return GetMaxActivePeakAlphaByKind(TourTireEffects::EPuffKind::RubberSmoke);
}

float FTourSmokePlumePool::GetMaxActiveRubberEndRadiusCm() const
{
	return GetMaxActiveEndRadiusCmByKind(TourTireEffects::EPuffKind::RubberSmoke);
}

float FTourSmokePlumePool::GetMaxActivePeakAlphaByKind(TourTireEffects::EPuffKind Kind) const
{
	float MaxAlpha = 0.f;
	for (const FPuff& P : Puffs)
	{
		if (P.bAlive && P.Kind == Kind && P.PeakAlpha > MaxAlpha)
		{
			MaxAlpha = P.PeakAlpha;
		}
	}
	return MaxAlpha;
}

float FTourSmokePlumePool::GetMaxActiveEndRadiusCmByKind(TourTireEffects::EPuffKind Kind) const
{
	float MaxRadius = 0.f;
	for (const FPuff& P : Puffs)
	{
		if (P.bAlive && P.Kind == Kind && P.EndRadiusCm > MaxRadius)
		{
			MaxRadius = P.EndRadiusCm;
		}
	}
	return MaxRadius;
}

// ============================================================================
// FTourWetSprayPool (Dedicated 1-DC 512-Pool Wet Tire Spray & Diffuser Roost)
// ============================================================================

void FTourWetSprayPool::Initialize()
{
	using namespace TourTireEffects::Constants;
	if (bInitialized)
	{
		Reset();
		return;
	}

	const int32 NumVerts = MaxWetSprayPuffs * 4;
	const int32 NumIndices = MaxWetSprayPuffs * 6;
	Vertices.SetNumZeroed(NumVerts);
	Normals.Init(FVector::UpVector, NumVerts);
	UV0.SetNumUninitialized(NumVerts);
	UV1.SetNumZeroed(NumVerts);
	Colors.Init(FLinearColor(0.56f, 0.60f, 0.66f, 0.f), NumVerts);
	Indices.SetNumUninitialized(NumIndices);

	for (int32 P = 0; P < MaxWetSprayPuffs; ++P)
	{
		const int32 V = P * 4;
		UV0[V + 0] = FVector2D(0.0, 0.0);
		UV0[V + 1] = FVector2D(1.0, 0.0);
		UV0[V + 2] = FVector2D(1.0, 1.0);
		UV0[V + 3] = FVector2D(0.0, 1.0);

		const int32 I = P * 6;
		Indices[I + 0] = V + 0;
		Indices[I + 1] = V + 1;
		Indices[I + 2] = V + 2;
		Indices[I + 3] = V + 0;
		Indices[I + 4] = V + 2;
		Indices[I + 5] = V + 3;
	}

	bInitialized = true;
	bSectionCreated = false;
	bMeshSectionVisible = false;
	ActivePuffBudget = MaxWetSprayPuffs;
	AdaptivePackPoolCap = MaxWetSprayPuffs;
	ActivePuffCount = 0;
	DensePuffCount = 0;
	TotalPuffsSpawned = 0;
	for (uint64& Cnt : SpawnedByLayer) { Cnt = 0; }
	SimTimeS = 0.0;
	for (FSprayPuff& Puff : Puffs) { Puff = FSprayPuff{}; }
	for (FCarSpraySlot& Slot : CarSlots) { Slot = FCarSpraySlot{}; }
}

void FTourWetSprayPool::Reset()
{
	if (!bInitialized)
	{
		Initialize();
		return;
	}
	AdaptivePackPoolCap = TourTireEffects::Constants::MaxWetSprayPuffs;
	ActivePuffCount = 0;
	DensePuffCount = 0;
	TotalPuffsSpawned = 0;
	for (uint64& Cnt : SpawnedByLayer) { Cnt = 0; }
	SimTimeS = 0.0;
	for (FSprayPuff& Puff : Puffs) { Puff.bAlive = false; }
	for (FCarSpraySlot& Slot : CarSlots) { Slot = FCarSpraySlot{}; }
}

void FTourWetSprayPool::SetActivePuffBudget(int32 PuffBudget)
{
	ActivePuffBudget = FMath::Clamp(PuffBudget, 64, TourTireEffects::Constants::MaxWetSprayPuffs);
}

void FTourWetSprayPool::SetAdaptivePackPoolCap(int32 PackPoolCap)
{
	AdaptivePackPoolCap = FMath::Clamp(PackPoolCap, 64, TourTireEffects::Constants::MaxWetSprayPuffs);
}

float FTourWetSprayPool::NextRand01(uint32& State)
{
	uint32 X = State;
	X ^= X << 13;
	X ^= X >> 17;
	X ^= X << 5;
	State = (X == 0u) ? 0x9E3779B9u : X;
	return static_cast<float>(State & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
}

int32 FTourWetSprayPool::FindOrAllocateCarSlot(uint32 CarId)
{
	using namespace TourTireEffects::Constants;
	int32 FreeIdx = INDEX_NONE;
	int32 OldestIdx = 0;
	double OldestTime = TNumericLimits<double>::Max();
	for (int32 I = 0; I < MaxTrackedCars; ++I)
	{
		if (CarSlots[I].bUsed && CarSlots[I].CarId == CarId)
		{
			CarSlots[I].LastSeenTimeS = SimTimeS;
			return I;
		}
		if (!CarSlots[I].bUsed && FreeIdx == INDEX_NONE)
		{
			FreeIdx = I;
		}
		if (CarSlots[I].LastSeenTimeS < OldestTime)
		{
			OldestTime = CarSlots[I].LastSeenTimeS;
			OldestIdx = I;
		}
	}
	const int32 Target = (FreeIdx != INDEX_NONE) ? FreeIdx : OldestIdx;
	CarSlots[Target] = FCarSpraySlot{};
	CarSlots[Target].bUsed = true;
	CarSlots[Target].CarId = CarId;
	CarSlots[Target].LastSeenTimeS = SimTimeS;
	for (int32 C = 0; C < WheelsPerCar; ++C)
	{
		uint32 Seed = 0x6C8E9CF5u ^ (CarId * 2654435761u) ^ (uint32(C + 1) * 2246822519u);
		CarSlots[Target].Wheels[C].RngState = Seed;
		// Decorrelate per-wheel initial accumulator phases so L/R rear tires never pulse in lockstep
		CarSlots[Target].Wheels[C].SpawnAccum = NextRand01(CarSlots[Target].Wheels[C].RngState);
		CarSlots[Target].Wheels[C].SplashAccum = NextRand01(CarSlots[Target].Wheels[C].RngState);
		CarSlots[Target].Wheels[C].VortexAccum = NextRand01(CarSlots[Target].Wheels[C].RngState);
	}
	return Target;
}

int32 FTourWetSprayPool::AcquirePuffSlot(uint32 CarId, bool bIsFocusCar)
{
	using namespace TourTireEffects::Constants;
	const int32 Budget = FMath::Clamp(FMath::Min(ActivePuffBudget, AdaptivePackPoolCap), 1, MaxWetSprayPuffs);
	const int32 PerCarCap = bIsFocusCar
		? FMath::Min(FocusCarWetSprayBudget, Budget)
		: FMath::Min(RivalPerCarWetSprayBudget, FMath::Max(12, Budget / 8));
	const int32 ScanLimit = FMath::Min(DensePuffCount, Budget);

	int32 OwnedCount = 0;
	int32 OldestOwnedIdx = INDEX_NONE;
	float OldestOwnedAge = -1.f;
	for (int32 I = 0; I < ScanLimit; ++I)
	{
		if (Puffs[I].bAlive && Puffs[I].OwnerCarId == CarId)
		{
			++OwnedCount;
			if (Puffs[I].AgeS > OldestOwnedAge)
			{
				OldestOwnedAge = Puffs[I].AgeS;
				OldestOwnedIdx = I;
			}
		}
	}
	if (OwnedCount >= PerCarCap && OldestOwnedIdx != INDEX_NONE)
	{
		return OldestOwnedIdx;
	}

	// Wave 2.2B (B1): O(1) append into densely compacted prefix [0 .. DensePuffCount).
	if (DensePuffCount < Budget)
	{
		return DensePuffCount++;
	}

	// Pool full: recycle oldest rival puff first when focus car needs a slot.
	int32 RecycleIdx = 0;
	float BestScore = -1.f;
	for (int32 I = 0; I < Budget; ++I)
	{
		const float AgeFrac = Puffs[I].AgeS / FMath::Max(Puffs[I].LifetimeS, 0.05f);
		const float PriorityBonus = (bIsFocusCar && !Puffs[I].bOwnerIsFocus) ? 1.5f : 0.f;
		const float Score = AgeFrac + PriorityBonus;
		if (Score > BestScore)
		{
			BestScore = Score;
			RecycleIdx = I;
		}
	}
	return RecycleIdx;
}

void FTourWetSprayPool::StepCar(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
	bool bIsFocusCar, float DistanceToCameraCm, float CameraFovDeg,
	const float (&LocalWetness)[4], const float (&LocalPuddleNorm)[4], const float (&LocalDryLine)[4],
	bool bRainLightTint, float DeltaSeconds, float RearRedLightDrive,
	const TourTireEffects::FWetSprayPackQuota& PackQuota,
	float RainStrobeDrive)
{
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		Initialize();
	}
	const float SafeDt = (FMath::IsFinite(DeltaSeconds) && DeltaSeconds > 0.f) ? FMath::Clamp(DeltaSeconds, 0.f, 0.25f) : 0.f;
	if (SafeDt <= 0.f || PackQuota.bSkipEmission)
	{
		return;
	}

	// FOV-scaled rival culling up to 150 m so telephoto TV Director keeps dramatic rival spray clouds.
	const float CullDistCm = TourTireEffects::ComputeWetSprayCullDistCm(CameraFovDeg);
	if (!bIsFocusCar && DistanceToCameraCm >= CullDistCm)
	{
		return;
	}
	const float RivalDistFrac = bIsFocusCar ? 0.f : FMath::Clamp(DistanceToCameraCm / FMath::Max(CullDistCm, 1000.f), 0.f, 1.f);
	const float QuotaRateScale = FMath::Clamp(PackQuota.SpawnRateScale, 0.f, 1.f);
	const float QuotaVortexRadiusScale = FMath::Clamp(PackQuota.VortexRadiusScale, 0.45f, 1.f);
	const float RivalRateScale = (bIsFocusCar ? 1.0f : FMath::Lerp(0.82f, 0.35f, RivalDistFrac)) * QuotaRateScale;

	const int32 SlotIdx = FindOrAllocateCarSlot(CarId);
	FCarSpraySlot& Slot = CarSlots[SlotIdx];

	for (int32 C = 0; C < WheelsPerCar; ++C)
	{
		const TourSlip::FWheelSlipVfxAudioState& W = Wheels[C];
		FWheelSprayEmitter& Em = Slot.Wheels[C];
		Em.CooldownS = FMath::Max(0.f, Em.CooldownS - SafeDt);

		if (W.bSupported == 0)
		{
			Em.SpawnAccum = 0.f;
			continue;
		}

		const FVector RawPos(W.ContactPointCm);
		const FVector RawNorm(W.ContactNormal);
		if (!TourTireEffects::IsFiniteVec(RawPos) || !TourTireEffects::IsFiniteVec(RawNorm))
		{
			continue;
		}

		const float SpeedMps = FMath::Abs(W.RoadSpeedMps);
		if (SpeedMps < WetSprayMinSpeedMps)
		{
			Em.SpawnAccum = 0.f;
			continue;
		}

		// Combine per-wheel wetness field with legacy SurfaceKind/WetSprayIntensity fallback;
		// riding on a carved Dynamic Dry Line (LocalDryLine -> 1) sharply suppresses both wet film and standing puddles!
		const float FieldWet = FMath::Clamp(LocalWetness[C], 0.f, 1.f);
		const float DryLine  = FMath::Clamp(LocalDryLine[C], 0.f, 1.f);
		const float Puddle   = FMath::Clamp(LocalPuddleNorm[C], 0.f, 1.f) * (1.0f - DryLine);
		const float LegacyWet = (W.SurfaceKind == TourSlip::ESurfaceKind::WetAsphalt)
			? FMath::Max(0.55f, W.WetSprayIntensity)
			: W.WetSprayIntensity;
		const float EffWet = FMath::Max(FieldWet, LegacyWet) * (1.0f - 0.85f * DryLine);

		if (EffWet <= WetSprayMinWetness)
		{
			Em.SpawnAccum = 0.f;
			Em.SplashAccum = 0.f;
			Em.VortexAccum = 0.f;
			continue;
		}

		// Speed^1.35 * EffWet * (1 + 1.8 * EffPuddle), strongly driven on rear wheels for ACC-Intense rooster-tails & diffuser wake.
		const bool bRearWheel = (C >= 2);
		const float SpeedFactor = FMath::Pow(FMath::Clamp((SpeedMps - 7.0f) / 38.0f, 0.f, 2.0f), 1.35f);
		const float SprayDrive = FMath::Clamp(SpeedFactor * EffWet * (1.0f + 1.8f * Puddle) * (bRearWheel ? 1.45f : 0.85f), 0.f, 1.8f);
		const float Intensity01 = FMath::Clamp(SprayDrive, 0.f, 1.f);
		const float DryLineRateScale = 1.0f - 0.72f * DryLine;

		const FVector Normal = RawNorm.GetSafeNormal(1e-4, FVector::UpVector);
		FVector LongAxis(W.WheelLongAxis);
		if (!TourTireEffects::IsFiniteVec(LongAxis))
		{
			LongAxis = FVector::ForwardVector;
		}
		LongAxis = (LongAxis - Normal * (LongAxis | Normal)).GetSafeNormal(1e-4, FVector::ForwardVector);
		const FVector SideAxis = (Normal ^ LongAxis).GetSafeNormal(1e-4, FVector::RightVector);
		const float SideSign = (C % 2) ? 1.0f : -1.0f;

		FVector HubVelCmS = FVector::ZeroVector;
		const FVector RawVel(W.WheelVelWorldMps);
		if (TourTireEffects::IsFiniteVec(RawVel))
		{
			HubVelCmS = RawVel * 100.0;
		}

		// ACC-Intense rival visibility boost when trailing closely in HeavyRain (<32 m ahead)
		const float CloseFollowBoost = (!bIsFocusCar && DistanceToCameraCm < 3200.f)
			? FMath::Lerp(1.22f, 1.0f, FMath::Clamp((DistanceToCameraCm - 600.f) / 2600.f, 0.f, 1.f))
			: 1.0f;
		// Visuals 2.2B Wave 1 + Visuals 3.1B: Strictly decouple outer-wheel brake crimson backscatter
		// from central 4 Hz FIA rain-light strobe and tighten rear crimson spread so braking plumes stay
		// deep crimson near lamps without painting a wide pink halo across the whole diffuser wake.
		const float BrakeRedDrive = (RearRedLightDrive > 0.05f) ? FMath::Clamp(RearRedLightDrive, 0.0f, 1.25f) : 0.0f;
		const float CenterRainStrobe = bRainLightTint ? FMath::Clamp(RainStrobeDrive, 0.0f, 1.0f) : 0.0f;
		const float DiffuserRedDrive = FMath::Max(BrakeRedDrive * 0.92f, CenterRainStrobe * 0.78f);
		const float AlphaCap = bIsFocusCar ? WetSprayFocusPeakAlphaCap : WetSprayRivalPeakAlphaCap;

		auto ComputeSprayRgb = [&](bool bAllowCrimson, float LayerRedDrive, float RedWeightScale, float RandVal) -> FLinearColor
		{
			FLinearColor MistRgb(0.56f, 0.62f, 0.70f, 1.f);
			if (bAllowCrimson && LayerRedDrive > 0.05f && RandVal > 0.14f)
			{
				const float ScatterWeight = FMath::Clamp((0.42f + 0.40f * Intensity01) * LayerRedDrive * RedWeightScale, 0.0f, 0.94f);
				// Keep cool-grey baseMist while pushing Col.r > 0.72 so M_TireWetSpray
				// fires deep ACES-safe crimson backscatter near the lamps and decays cleanly to cool grey aloft.
				MistRgb.R = 0.56f + 1.56f * ScatterWeight;
				MistRgb.G = FMath::Lerp(0.62f, 0.46f, ScatterWeight);
				MistRgb.B = FMath::Lerp(0.70f, 0.50f, ScatterWeight);
			}
			return MistRgb;
		};

		// ---------------------------------------------------------------------
		// Layer 0 (Route B): Continuous Vertex-Stitched World-Space Tire Water-Sheeting Ribbon Strip
		//   Emits a welded segment on every moving wet tick (zero accumulator cadence, zero 15 Hz strobe,
		//   zero discrete card gaps!) arching 0..54 cm directly off spinning rear/front tires into our
		//   Pure GPU Niagara 3-Emitter Volumetric Wake Tunnel.
		// ---------------------------------------------------------------------
		{
			const FVector CurAnchor = RawPos - LongAxis * (bRearWheel ? (bIsFocusCar ? 24.0 : 18.0) : 12.0)
				+ Normal * 2.5 + SideAxis * (SideSign * (bIsFocusCar ? 15.0 : 11.0));
			const float R0 = NextRand01(Em.RngState);
			const float R2 = NextRand01(Em.RngState);
			const float R3 = NextRand01(Em.RngState);
			const FVector SheetUp = (Normal * 0.88 + SideAxis * (SideSign * (0.26 + 0.16 * R2))).GetSafeNormal(1e-4, Normal);
			const float CurHeight = FMath::Lerp(28.f, 54.f, Intensity01) * (bRearWheel ? (bIsFocusCar ? 1.18f : 1.10f) : 0.62f) * (1.0f + 0.25f * Puddle);

			const double SegDistSq = Em.bHasLastRibbon ? FVector::DistSquared(CurAnchor, Em.LastRibbonPosCm) : 0.0;
			const bool bBreakRibbon = !Em.bHasLastRibbon || SegDistSq > (520.0 * 520.0) || DryLine > 0.72f || EffWet < 0.22f;
			if (bBreakRibbon)
			{
				Em.LastRibbonPosCm = CurAnchor;
				Em.LastRibbonUpAxis = SheetUp;
				Em.LastRibbonHeightCm = CurHeight;
				Em.bHasLastRibbon = (DryLine <= 0.72f && EffWet >= 0.22f);
			}
			else if (SegDistSq >= (6.0 * 6.0))
			{
				const float SegLenM = float(FMath::Sqrt(SegDistSq) * 0.01);
				const float U0 = Em.RibbonDistM * 0.42f;
				const float U1 = (Em.RibbonDistM + SegLenM) * 0.42f;
				Em.RibbonDistM += SegLenM;

				const int32 PuffIdx = AcquirePuffSlot(CarId, bIsFocusCar);
				FSprayPuff& Puff = Puffs[PuffIdx];
				Puff.bAlive = true;
				Puff.OwnerCarId = CarId;
				Puff.bOwnerIsFocus = bIsFocusCar;
				Puff.Layer = TourTireEffects::EWetSprayLayer::ContactSplash;
				Puff.bIsWaterSheetRibbon = true;
				Puff.VortexSign = 0.f;
				Puff.VortexSideAxis = SideAxis;
				Puff.PosCm = CurAnchor;
				Puff.RibbonPrevPosCm = Em.LastRibbonPosCm;
				Puff.RibbonUpAxis = SheetUp;
				Puff.RibbonPrevUpAxis = Em.LastRibbonUpAxis;
				Puff.SheetHeightCm = CurHeight;
				Puff.PrevSheetHeightCm = Em.LastRibbonHeightCm;
				Puff.RibbonU0 = U0;
				Puff.RibbonU1 = U1;
				// Strictly world-anchored liquid ribbon (zero tearing/slipping relative to tarmac!)
				Puff.VelCmS = FVector::ZeroVector;
				Puff.AgeS = 0.f;
				Puff.LifetimeS = bIsFocusCar
					? FMath::Lerp(0.16f, 0.26f, 0.55f * Intensity01 + 0.45f * Puddle)
					: FMath::Lerp(0.22f, 0.34f, 0.55f * Intensity01 + 0.45f * Puddle);
				Puff.StartRadiusCm = 16.f;
				Puff.EndRadiusCm = CurHeight;
				Puff.BuoyancyCmS2 = 0.f;
				Puff.RotationRad = 0.f;
				Puff.SpinRateRadS = 0.f;
				Puff.SeedPhase = R3 * 0.98f;
				const float SheetRedScale = bIsFocusCar ? 0.14f : 0.42f;
				Puff.BaseRgb = ComputeSprayRgb(bRearWheel, BrakeRedDrive, SheetRedScale, R0);
				const float SpeedScale01 = FMath::Clamp(FMath::Pow(FMath::Clamp((SpeedMps - 8.f) / 48.f, 0.f, 1.3f), 1.35f), 0.f, 1.f);
				Puff.PeakAlpha = FMath::Clamp(FMath::Lerp(0.14f, AlphaCap * 0.88f, Intensity01 * (0.45f + 0.55f * SpeedScale01)) * (0.88f + 0.28f * Puddle), 0.08f, AlphaCap * 0.90f);

				Em.LastRibbonPosCm = CurAnchor;
				Em.LastRibbonUpAxis = SheetUp;
				Em.LastRibbonHeightCm = CurHeight;

				++TotalPuffsSpawned;
				++SpawnedByLayer[static_cast<int32>(TourTireEffects::EWetSprayLayer::ContactSplash)];
			}
		}

		// Route B: When our Pure GPU Niagara 3-Emitter Volumetric Wake Tunnel is active at runtime,
		// retire CPU Layer 1 & Layer 2 billboard puffs completely (zero CPU oval bead chains!).
		// Standalone unit tests & Low-quality fallback retain full CPU 3-layer parity.
		if (bRibbonOnlyRuntime)
		{
			continue;
		}

		// ---------------------------------------------------------------------
		// Layer 1 (Route B): Grounded Streamwise Rooster-Tail Mist Sheets (kills giant rotating balls)
		// ---------------------------------------------------------------------
		const float SpawnRateHz = WetSprayMaxSpawnRateHz * FMath::Pow(Intensity01, 1.10f) * DryLineRateScale;
		Em.SpawnAccum = FMath::Min(Em.SpawnAccum + SpawnRateHz * RivalRateScale * SafeDt, 4.0f);
		if (Em.SpawnAccum >= 1.0f && Em.CooldownS <= 0.f)
		{
			const FVector SpawnOrigin = RawPos
				- LongAxis * (bRearWheel ? 46.0 : 24.0)
				+ Normal * (bRearWheel ? 24.0 : 12.0)
				+ SideAxis * (bRearWheel ? SideSign * 14.0 : SideSign * 16.0);

			const float SpacingCm = FMath::Lerp(WetSprayMinSpacingCm * 0.88f, WetSprayMinSpacingCm * 1.45f, RivalDistFrac);
			if (!Em.bHasLastSpawn || FVector::DistSquared(SpawnOrigin, Em.LastSpawnPosCm) >= FMath::Square(double(SpacingCm)))
			{
				Em.SpawnAccum -= 1.0f;
				Em.CooldownS = WetSprayMinCooldownS;
				Em.LastSpawnPosCm = SpawnOrigin;
				Em.bHasLastSpawn = true;

				const int32 PuffIdx = AcquirePuffSlot(CarId, bIsFocusCar);
				FSprayPuff& Puff = Puffs[PuffIdx];
				const float R0 = NextRand01(Em.RngState);
				const float R1 = NextRand01(Em.RngState);
				const float R2 = NextRand01(Em.RngState);
				const float R3 = NextRand01(Em.RngState);

				// Tight, grounded rooster-tail elevation (water falls under gravity instead of floating like smoke)
				const float UpDraftCmS = bRearWheel
					? (FMath::Lerp(48.f, 108.f, Intensity01) + R2 * 26.f)
					: (FMath::Lerp(24.f, 56.f, Intensity01) + R2 * 16.f);
				const float OutwardCmS = SideSign * (bRearWheel ? FMath::Lerp(18.f, 46.f, R0) : FMath::Lerp(26.f, 58.f, R0));

				Puff.bAlive = true;
				Puff.OwnerCarId = CarId;
				Puff.bOwnerIsFocus = bIsFocusCar;
				Puff.Layer = TourTireEffects::EWetSprayLayer::RoosterTail;
				Puff.bIsWaterSheetRibbon = false;
				Puff.VortexSign = bRearWheel ? (SideSign * 0.28f) : 0.f;
				Puff.VortexSideAxis = SideAxis;
				Puff.PosCm = SpawnOrigin + SideAxis * ((R0 - 0.5f) * 18.f) + Normal * (R2 * 8.f);
				Puff.VelCmS = HubVelCmS * (bRearWheel ? 0.38 : 0.28) + Normal * UpDraftCmS + SideAxis * OutwardCmS;
				Puff.AgeS = 0.f;
				Puff.LifetimeS = bRearWheel
					? FMath::Lerp(0.48f, 0.90f, 0.55f * Intensity01 + 0.45f * R1)
					: FMath::Lerp(0.28f, 0.50f, 0.55f * Intensity01 + 0.45f * R1);
				Puff.StartRadiusCm = bRearWheel ? (20.f + R0 * 7.f) : (13.f + R0 * 4.f);
				Puff.EndRadiusCm = bRearWheel
					? FMath::Lerp(74.f, 122.f, Intensity01)
					: FMath::Lerp(48.f, 76.f, Intensity01);
				Puff.BuoyancyCmS2 = bRearWheel ? -42.f : -54.f;
				Puff.RotationRad = R1 * UE_TWO_PI;
				Puff.SpinRateRadS = SideSign * (0.30f + 0.45f * R2);
				Puff.SeedPhase = R3 * 0.98f;
				const float RoosterRedScale = bIsFocusCar ? 0.35f : 0.78f;
				Puff.BaseRgb = ComputeSprayRgb(bRearWheel, BrakeRedDrive, RoosterRedScale, R0);

				// Streamlined core mist veil paired with 10.5k NS_TourSprayDropletsGPU liquid droplets
				const float RawPeak = FMath::Lerp(0.15f, AlphaCap * 0.86f, Intensity01) * (bRearWheel ? 1.0f : 0.60f) * CloseFollowBoost;
				Puff.PeakAlpha = FMath::Clamp(RawPeak, 0.06f, AlphaCap);

				++TotalPuffsSpawned;
				++SpawnedByLayer[static_cast<int32>(TourTireEffects::EWetSprayLayer::RoosterTail)];
			}
		}

		// ---------------------------------------------------------------------
		// Layer 2 (Route B): Tight Grounded Aerodynamic Diffuser Tunnel (kills 6 m V-wing butterfly clouds!)
		// ---------------------------------------------------------------------
		if (bRearWheel && SpeedMps >= 14.0f)
		{
			const float VortexRateHz = 26.0f * FMath::Pow(Intensity01, 1.15f) * DryLineRateScale;
			Em.VortexAccum = FMath::Min(Em.VortexAccum + VortexRateHz * RivalRateScale * SafeDt, 3.0f);
			if (Em.VortexAccum >= 1.0f)
			{
				Em.VortexAccum -= 1.0f;
				const int32 PuffIdx = AcquirePuffSlot(CarId, bIsFocusCar);
				FSprayPuff& Puff = Puffs[PuffIdx];
				const float R0 = NextRand01(Em.RngState);
				const float R1 = NextRand01(Em.RngState);
				const float R2 = NextRand01(Em.RngState);
				const float R3 = NextRand01(Em.RngState);

				const FVector DiffuserOrigin = RawPos
					- LongAxis * (62.0 + R0 * 22.0)
					+ Normal * (22.0 + R2 * 14.0)
					- SideAxis * (SideSign * (38.0 + R1 * 18.0));

				Puff.bAlive = true;
				Puff.OwnerCarId = CarId;
				Puff.bOwnerIsFocus = bIsFocusCar;
				Puff.Layer = TourTireEffects::EWetSprayLayer::DiffuserVortex;
				Puff.bIsWaterSheetRibbon = false;
				Puff.VortexSign = SideSign;
				Puff.VortexSideAxis = SideAxis;
				Puff.PosCm = DiffuserOrigin;
				// Tight low-altitude GT3 diffuser wake hugging 0..2.2 m above tarmac (zero sky-high V-wings!)
				Puff.VelCmS = HubVelCmS * 0.44 + Normal * (FMath::Lerp(42.f, 96.f, Intensity01) + R2 * 22.f)
					+ SideAxis * (SideSign * FMath::Lerp(6.f, 22.f, R0));
				Puff.AgeS = 0.f;
				Puff.LifetimeS = FMath::Lerp(0.82f, 1.45f, 0.55f * Intensity01 + 0.45f * R1);
				Puff.StartRadiusCm = 26.f + R0 * 8.f;
				Puff.EndRadiusCm = FMath::Lerp(98.f, 148.f, Intensity01) * (bIsFocusCar ? 0.68f : (0.94f * QuotaVortexRadiusScale));
				Puff.BuoyancyCmS2 = -36.f;
				Puff.RotationRad = R1 * UE_TWO_PI;
				Puff.SpinRateRadS = SideSign * (0.35f + 0.55f * R2);
				Puff.SeedPhase = R3 * 0.98f;
				const float VortexRedScale = bIsFocusCar ? 0.55f : 1.12f;
				Puff.BaseRgb = ComputeSprayRgb(true, DiffuserRedDrive, VortexRedScale, R0);

				const float RawVortexAlpha = FMath::Lerp(0.16f, AlphaCap * 0.88f, Intensity01) * CloseFollowBoost;
				Puff.PeakAlpha = FMath::Clamp(RawVortexAlpha, 0.07f, AlphaCap);

				++TotalPuffsSpawned;
				++SpawnedByLayer[static_cast<int32>(TourTireEffects::EWetSprayLayer::DiffuserVortex)];
			}
		}
	}
}

void FTourWetSprayPool::StepSimulationAndCommit(UTourVfxQuadMeshComponent* Mesh, const FVector& CameraPosCm,
	const FRotator& CameraRot, float DeltaSeconds, bool bVisible, const FVector3f& WindVelocityMps)
{
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		return;
	}

	const float SafeDt = FMath::Clamp(DeltaSeconds, 0.f, 0.25f);
	SimTimeS += SafeDt;
	const float DragDecay = (SafeDt > 0.f) ? FMath::Exp(-SafeDt / WetSprayWakeDragTauS) : 1.f;
	const FVector WindCmS(double(WindVelocityMps.X) * 100.0, double(WindVelocityMps.Y) * 100.0, 0.0);

	const FRotationMatrix CamMat(CameraRot);
	const FVector CamRight = CamMat.GetScaledAxis(EAxis::Y).GetSafeNormal(1e-4, FVector::RightVector);
	const FVector CamUp = CamMat.GetScaledAxis(EAxis::Z).GetSafeNormal(1e-4, FVector::UpVector);
	const FVector CamForward = CamMat.GetScaledAxis(EAxis::X).GetSafeNormal(1e-4, FVector::ForwardVector);
	const FVector SafeCamPos = TourTireEffects::IsFiniteVec(CameraPosCm) ? CameraPosCm : FVector::ZeroVector;

	// Wave 2.2B (B1): Advance alive puffs and stably compact into dense prefix [0 .. WriteIdx)
	// so UTourVfxQuadMeshComponent uploads & draws ONLY ActivePuffCount quads (zero dead holes).
	const int32 EffectiveBudget = FMath::Clamp(FMath::Min(ActivePuffBudget, AdaptivePackPoolCap), 1, MaxWetSprayPuffs);
	const int32 PrevDenseCount = FMath::Clamp(DensePuffCount, 0, MaxWetSprayPuffs);
	int32 WriteIdx = 0;
	for (int32 I = 0; I < PrevDenseCount; ++I)
	{
		FSprayPuff& Puff = Puffs[I];
		if (!Puff.bAlive)
		{
			continue;
		}
		Puff.AgeS += SafeDt;
		if (Puff.AgeS >= Puff.LifetimeS || WriteIdx >= EffectiveBudget)
		{
			Puff.bAlive = false;
			continue;
		}

		const float U = FMath::Clamp(Puff.AgeS / FMath::Max(Puff.LifetimeS, 0.05f), 0.f, 1.f);
		Puff.VelCmS *= DragDecay;
		Puff.VelCmS.Z += Puff.BuoyancyCmS2 * SafeDt;

		// Route B-v3: Eliminate symmetric curling U-shaped smoke horns (05_spa_bumper_heavyrain.png)!
		// Replace deterministic sin/cos horn curl with gentle streamwise turbulent eddy dispersion
		// and natural gravity settling; fine liquid arcs are simulated by NS_TourSprayDropletsGPU.
		if (FMath::Abs(Puff.VortexSign) > 0.01f)
		{
			const float Phase = Puff.SeedPhase * UE_TWO_PI + U * 5.2f;
			const float LatEddyCmS = FMath::Sin(Phase) * (18.0f + 16.0f * U);
			const float VertEddyCmS = FMath::Cos(Phase * 1.37f) * 10.0f - 14.0f * U;
			Puff.PosCm += (Puff.VortexSideAxis * double(LatEddyCmS) + FVector(0.0, 0.0, double(VertEddyCmS))) * double(SafeDt);
		}

		// Advect mist smoothly with restrained crosswind drift (world-anchored ribbons never slide/tear!)
		if (!Puff.bIsWaterSheetRibbon)
		{
			const float WindCarry = FMath::Lerp(0.12f, 0.24f, U);
			const FVector DeltaPos = (Puff.VelCmS + WindCmS * double(WindCarry)) * double(SafeDt);
			Puff.PosCm += DeltaPos;
		}
		Puff.RotationRad += Puff.SpinRateRadS * SafeDt;

		if (!TourTireEffects::IsFiniteVec(Puff.PosCm))
		{
			Puff.bAlive = false;
			continue;
		}
		if (WriteIdx != I)
		{
			Puffs[WriteIdx] = Puff;
		}
		++WriteIdx;
	}
	for (int32 I = WriteIdx; I < PrevDenseCount; ++I)
	{
		Puffs[I].bAlive = false;
	}
	DensePuffCount = WriteIdx;
	ActivePuffCount = WriteIdx;

	const bool bWantVisible = bVisible && (ActivePuffCount > 0);
	if (bWantVisible)
	{
		const bool bWriteNormals = !bSectionCreated || (Mesh && !Mesh->IsUnlitCompactVertexUpdate());
		const FVector BillNormal = -CamForward;
		for (int32 I = 0; I < ActivePuffCount; ++I)
		{
			const int32 BaseV = I * 4;
			const FSprayPuff& Puff = Puffs[I];

			const float U = FMath::Clamp(Puff.AgeS / FMath::Max(Puff.LifetimeS, 0.05f), 0.f, 1.f);
			const float ExpandT = 1.f - FMath::Pow(1.f - U, 1.55f);
			float RadiusCm = FMath::Lerp(Puff.StartRadiusCm, Puff.EndRadiusCm, ExpandT);

			// ACC-Intense screen-space radius clamp (allows immersive close-following wake occlusion without full-screen stall)
			const double DistToCamCm = FVector::Dist(Puff.PosCm, SafeCamPos);
			if (DistToCamCm > 50.0)
			{
				RadiusCm = FMath::Min(RadiusCm, float(DistToCamCm) * WetSprayMaxScreenRadRatio);
			}

			const float FadeIn = Puff.bIsWaterSheetRibbon ? TourSlip::SmoothStep(0.f, 0.04f, U) : TourSlip::SmoothStep(0.f, 0.10f, U);
			const float FadeOut = (U <= 0.30f) ? 1.f : FMath::Pow(FMath::Clamp((1.f - U) / 0.70f, 0.f, 1.f), 1.65f);
			const float AlphaCap = Puff.bOwnerIsFocus ? WetSprayFocusPeakAlphaCap : WetSprayRivalPeakAlphaCap;
			// Route B: Replace abrupt FocusCamFade kill cliff with smooth lateral-corridor immersion fade
			float FocusCamFade = 1.0f;
			if (Puff.bOwnerIsFocus)
			{
				const FVector ToP = Puff.PosCm - SafeCamPos;
				const double FwdD = FVector::DotProduct(ToP, CamForward);
				const double LatD = (ToP - CamForward * FwdD).Size();
				const float Corridor = FMath::Lerp(0.18f, 1.0f, TourSlip::SmoothStep(28.f, 88.f, float(LatD)));
				FocusCamFade = TourSlip::SmoothStep(55.f, 130.f, float(DistToCamCm))
					* FMath::Lerp(Corridor, 1.0f, TourSlip::SmoothStep(130.f, 290.f, float(DistToCamCm)));
			}
			const float Alpha = FMath::Clamp(Puff.PeakAlpha * FadeIn * FadeOut * FocusCamFade, 0.f, AlphaCap);

			if (Puff.bIsWaterSheetRibbon)
			{
				// World-anchored vertex-stitched continuous water-sheeting ribbon hugging tarmac (0..54 cm)
				const float HCur = Puff.SheetHeightCm * FMath::Lerp(0.85f, 1.18f, ExpandT);
				const float HPrev = Puff.PrevSheetHeightCm * FMath::Lerp(0.85f, 1.18f, ExpandT);
				Vertices[BaseV + 0] = Puff.RibbonPrevPosCm;
				Vertices[BaseV + 1] = Puff.PosCm;
				Vertices[BaseV + 2] = Puff.PosCm + Puff.RibbonUpAxis * double(HCur);
				Vertices[BaseV + 3] = Puff.RibbonPrevPosCm + Puff.RibbonPrevUpAxis * double(HPrev);
				// Continuous world-distance UVs eliminate discrete per-quad seams completely!
				UV0[BaseV + 0] = FVector2D(Puff.RibbonU0, 0.0);
				UV0[BaseV + 1] = FVector2D(Puff.RibbonU1, 0.0);
				UV0[BaseV + 2] = FVector2D(Puff.RibbonU1, 1.0);
				UV0[BaseV + 3] = FVector2D(Puff.RibbonU0, 1.0);
			}
			else
			{
				const float CosR = FMath::Cos(Puff.RotationRad);
				const float SinR = FMath::Sin(Puff.RotationRad);
				const float WidthScale = (Puff.Layer == TourTireEffects::EWetSprayLayer::DiffuserVortex) ? 1.18f : 1.12f;
				const float HeightScale = (Puff.Layer == TourTireEffects::EWetSprayLayer::DiffuserVortex) ? 0.66f : 0.74f;
				const FVector RVec = (CamRight * CosR + CamUp * SinR) * (RadiusCm * WidthScale);
				const FVector UVec = (-CamRight * SinR + CamUp * CosR) * (RadiusCm * HeightScale);

				Vertices[BaseV + 0] = Puff.PosCm - RVec - UVec;
				Vertices[BaseV + 1] = Puff.PosCm + RVec - UVec;
				Vertices[BaseV + 2] = Puff.PosCm + RVec + UVec;
				Vertices[BaseV + 3] = Puff.PosCm - RVec + UVec;
				UV0[BaseV + 0] = FVector2D(0.0, 0.0);
				UV0[BaseV + 1] = FVector2D(1.0, 0.0);
				UV0[BaseV + 2] = FVector2D(1.0, 1.0);
				UV0[BaseV + 3] = FVector2D(0.0, 1.0);
			}

			if (bWriteNormals)
			{
				Normals[BaseV + 0] = BillNormal;
				Normals[BaseV + 1] = BillNormal;
				Normals[BaseV + 2] = BillNormal;
				Normals[BaseV + 3] = BillNormal;
			}

			// Pack layer index in integer part of UV1.x (0=ContactSplash, 1=RoosterTail, 2=DiffuserVortex) + seed in frac
			const float PackedLayerSeed = static_cast<float>(static_cast<uint8>(Puff.Layer)) + FMath::Clamp(Puff.SeedPhase, 0.0f, 0.98f);
			const FVector2D PuffMeta(PackedLayerSeed, U);
			UV1[BaseV + 0] = PuffMeta;
			UV1[BaseV + 1] = PuffMeta;
			UV1[BaseV + 2] = PuffMeta;
			UV1[BaseV + 3] = PuffMeta;

			FLinearColor C = Puff.BaseRgb;
			C.A = Alpha;
			Colors[BaseV + 0] = C;
			Colors[BaseV + 1] = C;
			Colors[BaseV + 2] = C;
			Colors[BaseV + 3] = C;
		}
	}

	if (Mesh)
	{
		if (bWantVisible)
		{
			if (!bSectionCreated)
			{
				Mesh->CreateMeshSection_LinearColor(
					0,
					Vertices,
					Indices,
					Normals,
					UV0,
					UV1,
					Colors,
					true,
					ActivePuffCount);
				bSectionCreated = true;
				bMeshSectionVisible = true;
			}
			else
			{
				Mesh->UpdateMeshSection_LinearColor(
					0,
					Vertices,
					Normals,
					UV0,
					UV1,
					Colors,
					true,
					ActivePuffCount);
				if (!bMeshSectionVisible)
				{
					Mesh->SetMeshSectionVisible(0, true);
					bMeshSectionVisible = true;
				}
			}
		}
		else if (bSectionCreated && bMeshSectionVisible)
		{
			Mesh->SetMeshSectionVisible(0, false);
			bMeshSectionVisible = false;
		}
	}
	else
	{
		bMeshSectionVisible = bWantVisible;
	}
}

int32 FTourWetSprayPool::GetActivePuffCountByLayer(TourTireEffects::EWetSprayLayer Layer) const
{
	int32 Count = 0;
	for (const FSprayPuff& P : Puffs)
	{
		if (P.bAlive && P.Layer == Layer)
		{
			++Count;
		}
	}
	return Count;
}

uint64 FTourWetSprayPool::GetTotalPuffsSpawnedByLayer(TourTireEffects::EWetSprayLayer Layer) const
{
	const int32 Idx = static_cast<int32>(Layer);
	return (Idx >= 0 && Idx < 3) ? SpawnedByLayer[Idx] : 0;
}

uint64 FTourWetSprayPool::GetAllocatedBytes() const
{
	return Vertices.GetAllocatedSize() + Indices.GetAllocatedSize() + Normals.GetAllocatedSize()
		+ UV0.GetAllocatedSize() + UV1.GetAllocatedSize() + Colors.GetAllocatedSize();
}

bool FTourWetSprayPool::HasFiniteVertices() const
{
	for (const FVector& V : Vertices)
	{
		if (!TourTireEffects::IsFiniteVec(V))
		{
			return false;
		}
	}
	return true;
}

float FTourWetSprayPool::GetMaxActivePeakAlpha() const
{
	float MaxA = 0.f;
	for (const FSprayPuff& P : Puffs)
	{
		if (P.bAlive && P.PeakAlpha > MaxA)
		{
			MaxA = P.PeakAlpha;
		}
	}
	return MaxA;
}

float FTourWetSprayPool::GetMaxActiveRivalPeakAlpha() const
{
	float MaxA = 0.f;
	for (const FSprayPuff& P : Puffs)
	{
		if (P.bAlive && !P.bOwnerIsFocus && P.PeakAlpha > MaxA)
		{
			MaxA = P.PeakAlpha;
		}
	}
	return MaxA;
}

FLinearColor FTourWetSprayPool::GetMaxRedActiveBaseRgbByLayer(TourTireEffects::EWetSprayLayer Layer) const
{
	FLinearColor Best(0.f, 0.f, 0.f, 0.f);
	for (const FSprayPuff& P : Puffs)
	{
		if (P.bAlive && P.Layer == Layer && P.BaseRgb.R > Best.R)
		{
			Best = P.BaseRgb;
		}
	}
	return Best;
}

// ============================================================================
// FTourUndertraySparksPool (Visuals 3.1B — Physically Gated Dry-Track Sparks)
// ============================================================================

void FTourUndertraySparksPool::Initialize()
{
	using namespace TourTireEffects::Constants;
	if (bInitialized)
	{
		Reset();
		return;
	}

	const int32 NumVerts = MaxSparkStreaks * 4;
	const int32 NumIndices = MaxSparkStreaks * 6;
	Vertices.SetNumZeroed(NumVerts);
	Normals.Init(FVector::UpVector, NumVerts);
	UV0.SetNumUninitialized(NumVerts);
	UV1.SetNumZeroed(NumVerts);
	Colors.Init(FLinearColor(1.f, 1.f, 1.f, 0.f), NumVerts);
	Indices.SetNumUninitialized(NumIndices);

	for (int32 S = 0; S < MaxSparkStreaks; ++S)
	{
		const int32 V = S * 4;
		UV0[V + 0] = FVector2D(0.0, 0.0);
		UV0[V + 1] = FVector2D(1.0, 0.0);
		UV0[V + 2] = FVector2D(1.0, 1.0);
		UV0[V + 3] = FVector2D(0.0, 1.0);

		const int32 I = S * 6;
		Indices[I + 0] = V + 0;
		Indices[I + 1] = V + 1;
		Indices[I + 2] = V + 2;
		Indices[I + 3] = V + 0;
		Indices[I + 4] = V + 2;
		Indices[I + 5] = V + 3;
	}

	bInitialized = true;
	bSectionCreated = false;
	bMeshSectionVisible = false;
	ActiveSparkCount = 0;
	DenseSparkCount = 0;
	TotalSparksSpawned = 0;
	SimTimeS = 0.0;
	for (FSpark& Sp : Sparks) { Sp = FSpark{}; }
	for (FCarSparkEmitter& Em : CarSlots) { Em = FCarSparkEmitter{}; }
}

void FTourUndertraySparksPool::Reset()
{
	if (!bInitialized)
	{
		Initialize();
		return;
	}
	ActiveSparkCount = 0;
	DenseSparkCount = 0;
	TotalSparksSpawned = 0;
	SimTimeS = 0.0;
	for (FSpark& Sp : Sparks) { Sp.bAlive = false; }
	for (FCarSparkEmitter& Em : CarSlots) { Em = FCarSparkEmitter{}; }
}

float FTourUndertraySparksPool::NextRand01(uint32& State)
{
	uint32 X = State;
	X ^= X << 13;
	X ^= X >> 17;
	X ^= X << 5;
	State = (X == 0u) ? 0x517CC1B7u : X;
	return static_cast<float>(State & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
}

int32 FTourUndertraySparksPool::FindOrAllocateCarSlot(uint32 CarId)
{
	using namespace TourTireEffects::Constants;
	int32 FreeIdx = INDEX_NONE;
	int32 OldestIdx = 0;
	double OldestTime = TNumericLimits<double>::Max();
	for (int32 I = 0; I < MaxTrackedCars; ++I)
	{
		if (CarSlots[I].bUsed && CarSlots[I].CarId == CarId)
		{
			CarSlots[I].LastSeenTimeS = SimTimeS;
			return I;
		}
		if (!CarSlots[I].bUsed && FreeIdx == INDEX_NONE)
		{
			FreeIdx = I;
		}
		if (CarSlots[I].LastSeenTimeS < OldestTime)
		{
			OldestTime = CarSlots[I].LastSeenTimeS;
			OldestIdx = I;
		}
	}
	const int32 Target = (FreeIdx != INDEX_NONE) ? FreeIdx : OldestIdx;
	CarSlots[Target] = FCarSparkEmitter{};
	CarSlots[Target].bUsed = true;
	CarSlots[Target].CarId = CarId;
	CarSlots[Target].LastSeenTimeS = SimTimeS;
	CarSlots[Target].RngState = 0x517CC1B7u ^ (CarId * 2654435761u);
	return Target;
}

int32 FTourUndertraySparksPool::AcquireSparkSlot()
{
	using namespace TourTireEffects::Constants;
	if (DenseSparkCount < MaxSparkStreaks)
	{
		return DenseSparkCount++;
	}
	int32 OldestIdx = 0;
	float BestFrac = -1.f;
	for (int32 I = 0; I < MaxSparkStreaks; ++I)
	{
		const float Frac = Sparks[I].AgeS / FMath::Max(Sparks[I].LifetimeS, 0.04f);
		if (Frac > BestFrac)
		{
			BestFrac = Frac;
			OldestIdx = I;
		}
	}
	return OldestIdx;
}

void FTourUndertraySparksPool::StepCar(uint32 CarId, const TourTireEffects::FUndertrayBottomingSample& Sample,
	float DistanceToCameraCm, float DeltaSeconds)
{
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		Initialize();
	}
	const float SafeDt = (FMath::IsFinite(DeltaSeconds) && DeltaSeconds > 0.f) ? FMath::Clamp(DeltaSeconds, 0.f, 0.25f) : 0.f;
	if (SafeDt <= 0.f || DistanceToCameraCm >= SparkCullDistCm)
	{
		return;
	}

	const float Intensity = TourTireEffects::EvaluateUndertrayBottomingIntensity(Sample);
	if (Intensity <= 1.e-4f || !TourTireEffects::IsFiniteVec(Sample.OriginWorldCm))
	{
		return;
	}

	const int32 SlotIdx = FindOrAllocateCarSlot(CarId);
	FCarSparkEmitter& Em = CarSlots[SlotIdx];
	Em.SpawnAccum = FMath::Min(Em.SpawnAccum + SparkMaxSpawnRateHz * Intensity * SafeDt, 14.0f);

	const FVector Fwd = Sample.CarForward.GetSafeNormal(1.e-4, FVector::ForwardVector);
	const FVector Right = Sample.CarRight.GetSafeNormal(1.e-4, FVector::RightVector);
	const FVector Up = Sample.SurfaceNormal.GetSafeNormal(1.e-4, FVector::UpVector);
	const FVector CarVel = TourTireEffects::IsFiniteVec(Sample.CarVelocityCmS)
		? Sample.CarVelocityCmS
		: (Fwd * double(Sample.SpeedMps * 100.0f));

	while (Em.SpawnAccum >= 1.0f)
	{
		Em.SpawnAccum -= 1.0f;
		const int32 Idx = AcquireSparkSlot();
		FSpark& Sp = Sparks[Idx];
		const float R0 = NextRand01(Em.RngState);
		const float R1 = NextRand01(Em.RngState);
		const float R2 = NextRand01(Em.RngState);
		const float R3 = NextRand01(Em.RngState);

		// Spawn beneath the titanium skid-block span (+/- 52 cm across flat floor)
		const double LatOffCm = (double(R0) - 0.5) * 104.0;
		const double LongOffCm = (double(R1) - 0.5) * 45.0;
		Sp.bAlive = true;
		Sp.GroundZCm = float(Sample.OriginWorldCm.Z) - 2.5f;
		Sp.PosCm = Sample.OriginWorldCm + Right * LatOffCm + Fwd * LongOffCm + Up * (2.5 + double(R2) * 3.0);

		// High-velocity rearward spark ejection: drags behind car at 32..58% of car speed + slight lateral/upward fan
		const double CarryFrac = FMath::Lerp(0.32, 0.58, double(R3));
		const double LatKickCmS = ((double(R0) - 0.5) * 2.0) * FMath::Lerp(140.0, 420.0, double(Intensity));
		const double UpKickCmS = FMath::Lerp(45.0, 210.0, double(R2)) * (0.65 + 0.55 * double(Intensity));
		Sp.VelCmS = CarVel * CarryFrac + Right * LatKickCmS + Up * UpKickCmS;
		Sp.AgeS = 0.0f;
		Sp.LifetimeS = FMath::Lerp(0.11f, 0.28f, 0.45f * Intensity + 0.55f * R1);
		Sp.HalfWidthCm = FMath::Lerp(0.95f, 1.65f, R3);
		Sp.Brightness = FMath::Lerp(0.75f, 1.25f, Intensity * (0.65f + 0.35f * R2));
		++TotalSparksSpawned;
	}
}

void FTourUndertraySparksPool::StepSimulationAndCommit(UTourVfxQuadMeshComponent* Mesh, const FVector& CameraPosCm,
	float DeltaSeconds, bool bVisible)
{
	using namespace TourTireEffects::Constants;
	if (!bInitialized)
	{
		return;
	}
	const float SafeDt = FMath::Clamp(DeltaSeconds, 0.f, 0.25f);
	SimTimeS += SafeDt;

	const FVector SafeCamPos = TourTireEffects::IsFiniteVec(CameraPosCm) ? CameraPosCm : FVector::ZeroVector;
	const int32 PrevDense = FMath::Clamp(DenseSparkCount, 0, MaxSparkStreaks);
	const float AirDrag = (SafeDt > 0.f) ? FMath::Exp(-SafeDt * 3.2f) : 1.0f;

	int32 WriteIdx = 0;
	for (int32 I = 0; I < PrevDense; ++I)
	{
		FSpark& Sp = Sparks[I];
		if (!Sp.bAlive)
		{
			continue;
		}
		Sp.AgeS += SafeDt;
		if (Sp.AgeS >= Sp.LifetimeS)
		{
			Sp.bAlive = false;
			continue;
		}
		Sp.VelCmS *= AirDrag;
		Sp.VelCmS.Z -= 981.0 * double(SafeDt);
		Sp.PosCm += Sp.VelCmS * double(SafeDt);
		// Crisp ballistic bounce off dry asphalt surface
		if (Sp.PosCm.Z < double(Sp.GroundZCm) + 1.5 && Sp.VelCmS.Z < 0.0)
		{
			Sp.PosCm.Z = double(Sp.GroundZCm) + 1.5;
			Sp.VelCmS.Z = -Sp.VelCmS.Z * 0.42;
			Sp.VelCmS.X *= 0.88;
			Sp.VelCmS.Y *= 0.88;
		}
		if (!TourTireEffects::IsFiniteVec(Sp.PosCm) || !TourTireEffects::IsFiniteVec(Sp.VelCmS))
		{
			Sp.bAlive = false;
			continue;
		}
		if (WriteIdx != I)
		{
			Sparks[WriteIdx] = Sp;
		}
		++WriteIdx;
	}
	for (int32 I = WriteIdx; I < PrevDense; ++I)
	{
		Sparks[I].bAlive = false;
	}
	DenseSparkCount = WriteIdx;
	ActiveSparkCount = WriteIdx;

	const bool bWantVisible = bVisible && (ActiveSparkCount > 0);
	if (bWantVisible)
	{
		for (int32 I = 0; I < ActiveSparkCount; ++I)
		{
			const int32 BaseV = I * 4;
			const FSpark& Sp = Sparks[I];
			const float U = FMath::Clamp(Sp.AgeS / FMath::Max(Sp.LifetimeS, 0.04f), 0.f, 1.f);
			const double SpeedCmS = Sp.VelCmS.Size();
			const FVector VelDir = (SpeedCmS > 1.0) ? (Sp.VelCmS / SpeedCmS) : FVector::ForwardVector;
			const double StreakLenCm = FMath::Clamp(SpeedCmS * 0.022, 14.0, 72.0);

			const FVector ToCam = (SafeCamPos - Sp.PosCm).GetSafeNormal(1.e-4, FVector::UpVector);
			FVector SideAxis = (VelDir ^ ToCam).GetSafeNormal(1.e-4, FVector::RightVector);
			const double DistCm = FVector::Dist(SafeCamPos, Sp.PosCm);
			const double HalfW = FMath::Max(double(Sp.HalfWidthCm), DistCm * 0.00055);

			const FVector HeadPos = Sp.PosCm;
			const FVector TailPos = Sp.PosCm - VelDir * StreakLenCm;
			Vertices[BaseV + 0] = TailPos - SideAxis * HalfW;
			Vertices[BaseV + 1] = HeadPos - SideAxis * HalfW;
			Vertices[BaseV + 2] = HeadPos + SideAxis * HalfW;
			Vertices[BaseV + 3] = TailPos + SideAxis * HalfW;

			const FVector2D Meta(U, 0.0);
			UV1[BaseV + 0] = Meta;
			UV1[BaseV + 1] = Meta;
			UV1[BaseV + 2] = Meta;
			UV1[BaseV + 3] = Meta;

			const float Fade = FMath::Pow(1.0f - U, 1.35f);
			const FLinearColor C(1.0f, 1.0f, 1.0f, FMath::Clamp(Sp.Brightness * Fade, 0.0f, 1.5f));
			Colors[BaseV + 0] = C;
			Colors[BaseV + 1] = C;
			Colors[BaseV + 2] = C;
			Colors[BaseV + 3] = C;
		}
	}

	if (Mesh)
	{
		if (bWantVisible)
		{
			if (!bSectionCreated)
			{
				Mesh->CreateMeshSection_LinearColor(
					0, Vertices, Indices, Normals, UV0, UV1, Colors, false, ActiveSparkCount);
				bSectionCreated = true;
				bMeshSectionVisible = true;
			}
			else
			{
				Mesh->UpdateMeshSection_LinearColor(
					0, Vertices, Normals, UV0, UV1, Colors, false, ActiveSparkCount);
				if (!bMeshSectionVisible)
				{
					Mesh->SetMeshSectionVisible(0, true);
					bMeshSectionVisible = true;
				}
			}
		}
		else if (bSectionCreated && bMeshSectionVisible)
		{
			Mesh->SetMeshSectionVisible(0, false);
			bMeshSectionVisible = false;
		}
	}
	else
	{
		bMeshSectionVisible = bWantVisible;
	}
}

bool FTourUndertraySparksPool::HasFiniteVertices() const
{
	for (const FVector& V : Vertices)
	{
		if (!TourTireEffects::IsFiniteVec(V))
		{
			return false;
		}
	}
	return true;
}

// ============================================================================
// ATourTireEffectsManager
// ============================================================================

ATourTireEffectsManager::ATourTireEffectsManager()
{
	PrimaryActorTick.bCanEverTick = false;
	SetCanBeDamaged(false);
	bRelevantForLevelBounds = false;

	SkidmarkMesh = CreateDefaultSubobject<UTourVfxQuadMeshComponent>(TEXT("DynamicSkidmarks"));
	SetRootComponent(SkidmarkMesh);
	ConfigureVfxMeshComponent(SkidmarkMesh);
	// Visuals 3.1B: Lit M_DynamicSkidmark (MSM_DefaultLit / TLM_Surface) needs accurate per-quad road normals.
	SkidmarkMesh->SetUnlitCompactVertexUpdate(false);

	SmokeMesh = CreateDefaultSubobject<UTourVfxQuadMeshComponent>(TEXT("TireSmokePlume"));
	SmokeMesh->SetupAttachment(SkidmarkMesh);
	ConfigureVfxMeshComponent(SmokeMesh);
	SmokeMesh->TranslucencySortPriority = 1;

	WetSprayMesh = CreateDefaultSubobject<UTourVfxQuadMeshComponent>(TEXT("TireWetSpray"));
	WetSprayMesh->SetupAttachment(SkidmarkMesh);
	ConfigureVfxMeshComponent(WetSprayMesh);
	// Strictly below TourExhaustBackfire::FlameMesh (2) so backfire flames punch through spray.
	WetSprayMesh->TranslucencySortPriority = 1;

	UndertraySparksMesh = CreateDefaultSubobject<UTourVfxQuadMeshComponent>(TEXT("UndertraySparks"));
	UndertraySparksMesh->SetupAttachment(SkidmarkMesh);
	ConfigureVfxMeshComponent(UndertraySparksMesh);
	UndertraySparksMesh->TranslucencySortPriority = 2;

	SprayDropletNiagaraComp = CreateDefaultSubobject<UNiagaraComponent>(TEXT("WetSprayDropletsNiagara"));
	SprayDropletNiagaraComp->SetupAttachment(SkidmarkMesh);
	SprayDropletNiagaraComp->SetMobility(EComponentMobility::Movable);
	SprayDropletNiagaraComp->bAutoActivate = false;
	SprayDropletNiagaraComp->SetCastShadow(false);
	SprayDropletNiagaraComp->bCastContactShadow = false;
	SprayDropletNiagaraComp->bAffectDistanceFieldLighting = false;
	SprayDropletNiagaraComp->bAffectDynamicIndirectLighting = false;
	SprayDropletNiagaraComp->bVisibleInRayTracing = false;
	SprayDropletNiagaraComp->bRenderInDepthPass = false;
	SprayDropletNiagaraComp->SetReceivesDecals(false);
	SprayDropletNiagaraComp->TranslucencySortPriority = 2;
	SprayDropletNiagaraComp->SetVisibility(false, false);
	SprayDropletNiagaraComp->SetComponentTickEnabled(false);
}

void ATourTireEffectsManager::ConfigureVfxMeshComponent(UTourVfxQuadMeshComponent* Mesh)
{
	if (!Mesh)
	{
		return;
	}
	Mesh->SetMobility(EComponentMobility::Movable);
	Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Mesh->SetGenerateOverlapEvents(false);
	Mesh->SetCanEverAffectNavigation(false);
	Mesh->SetCastShadow(false);
	Mesh->bCastContactShadow = false;
	Mesh->bAffectDistanceFieldLighting = false;
	Mesh->bAffectDynamicIndirectLighting = false;
	Mesh->bAffectIndirectLightingWhileHidden = false;
	Mesh->SetReceivesDecals(false);
	Mesh->bRenderInMainPass = true;
	Mesh->bRenderInDepthPass = false;
	Mesh->bVisibleInRayTracing = false;
}

void ATourTireEffectsManager::BeginPlay()
{
	Super::BeginPlay();
	InitializeEffects();
}

void ATourTireEffectsManager::InitializeEffects()
{
	using namespace TourTireEffects::Constants;
	if (bInitialized)
	{
		return;
	}

	ConfigureVfxMeshComponent(SkidmarkMesh);
	if (SkidmarkMesh)
	{
		SkidmarkMesh->SetUnlitCompactVertexUpdate(false);
	}
	ConfigureVfxMeshComponent(SmokeMesh);
	ConfigureVfxMeshComponent(WetSprayMesh);
	ConfigureVfxMeshComponent(UndertraySparksMesh);
	if (WetSprayMesh)
	{
		WetSprayMesh->TranslucencySortPriority = 1;
	}
	if (UndertraySparksMesh)
	{
		UndertraySparksMesh->TranslucencySortPriority = 2;
	}

	SkidmarkPool.Initialize();
	SmokePool.Initialize();
	WetSprayPool.Initialize();
	UndertraySparksPool.Initialize();

	if (UMaterialInterface* SkidMat = LoadObject<UMaterialInterface>(nullptr, SkidmarkMaterialPath))
	{
		SkidmarkMID = UMaterialInstanceDynamic::Create(SkidMat, this);
		if (SkidmarkMID)
		{
			SkidmarkMID->SetScalarParameterValue(TEXT("RingCapacity"), static_cast<float>(SkidmarkPool.GetActiveQuadBudget()));
			SkidmarkMID->SetScalarParameterValue(TEXT("RingFadeQuads"), static_cast<float>(SkidFadeQuads));
			for (int32 Sec = 0; Sec < SkidNumGpuSections; ++Sec)
			{
				SkidmarkMesh->SetMaterial(Sec, SkidmarkMID);
			}
		}
	}

	if (UMaterialInterface* SmokeMat = LoadObject<UMaterialInterface>(nullptr, SmokeMaterialPath))
	{
		SmokeMID = UMaterialInstanceDynamic::Create(SmokeMat, this);
		if (SmokeMID)
		{
			SmokeMesh->SetMaterial(0, SmokeMID);
		}
	}

	if (UMaterialInterface* SprayMat = LoadObject<UMaterialInterface>(nullptr, WetSprayMaterialPath))
	{
		WetSprayMID = UMaterialInstanceDynamic::Create(SprayMat, this);
		if (WetSprayMID && WetSprayMesh)
		{
			WetSprayMesh->SetMaterial(0, WetSprayMID);
		}
	}

	if (UMaterialInterface* SparkMat = LoadObject<UMaterialInterface>(nullptr, UndertraySparksMaterialPath))
	{
		UndertraySparksMID = UMaterialInstanceDynamic::Create(SparkMat, this);
		if (UndertraySparksMID && UndertraySparksMesh)
		{
			UndertraySparksMesh->SetMaterial(0, UndertraySparksMID);
		}
	}

	SyncSunLighting(GetWorld());
	bInitialized = true;
}

void ATourTireEffectsManager::SyncSunLighting(UWorld* World)
{
	// Fixed Wave 2A: Never lock out lighting updates after frame 0 (old bSunSynced one-shot bug).
	// Continuously sync sun direction/color & live MPC_TourWeather.SunAndSkyTint when atmosphere changes.
	if (!World || !SmokeMID)
	{
		return;
	}

	FVector SunDir(0.45, -0.35, 0.82);
	FLinearColor SunCol(1.0f, 0.96f, 0.88f, 1.0f);
	const UDirectionalLightComponent* Sun = CachedSunLight.Get();
	if (!IsValid(Sun))
	{
		Sun = nullptr;
		for (TActorIterator<AActor> It(World); It; ++It)
		{
			if (UDirectionalLightComponent* FoundSun = It->FindComponentByClass<UDirectionalLightComponent>())
			{
				CachedSunLight = FoundSun;
				Sun = FoundSun;
				break;
			}
		}
	}
	const bool bFoundSun = (Sun != nullptr);
	if (bFoundSun)
	{
		SunDir = (-Sun->GetForwardVector()).GetSafeNormal(1e-4, SunDir);
		const float LuxScale = FMath::Clamp(Sun->Intensity / 11.4f, 0.08f, 1.25f);
		SunCol = Sun->GetLightColor() * LuxScale;
		SunCol.A = 1.0f;
	}

	FLinearColor SkyTint(0.42f, 0.50f, 0.62f, 1.0f);
	if (const UTourWeatherSubsystem* WxSub = World->GetSubsystem<UTourWeatherSubsystem>())
	{
		SkyTint = WxSub->GetVisualState().SunAndSkyTint;
	}
	else if (bFoundSun)
	{
		SkyTint = FLinearColor(0.42f, 0.50f, 0.62f, 1.0f);
	}

	const bool bSunChanged = !LastSyncedSunDir.Equals(SunDir, 1.e-3)
		|| !LastSyncedSunColor.Equals(SunCol, 1.e-3f)
		|| !LastSyncedSkyTint.Equals(SkyTint, 1.e-3f);
	if (SunSyncUpdateCount == 0 || bSunChanged)
	{
		SmokeMID->SetVectorParameterValue(TEXT("SunDirection"), FLinearColor(float(SunDir.X), float(SunDir.Y), float(SunDir.Z), 0.f));
		SmokeMID->SetVectorParameterValue(TEXT("SunColor"), SunCol);
		SmokeMID->SetVectorParameterValue(TEXT("SkyAmbientColor"), SkyTint);
		LastSyncedSunDir = SunDir;
		LastSyncedSunColor = SunCol;
		LastSyncedSkyTint = SkyTint;
		++SunSyncUpdateCount;
	}
}

void ATourTireEffectsManager::ResetEffects()
{
	SkidmarkPool.Reset();
	SmokePool.Reset();
	WetSprayPool.Reset();
	UndertraySparksPool.Reset();
	SkidmarkPool.CommitToMesh(SkidmarkMesh, SkidmarkMID, false);
	SmokePool.StepSimulationAndCommit(SmokeMesh, FVector::ZeroVector, FRotator::ZeroRotator, 0.f, false);
	WetSprayPool.StepSimulationAndCommit(WetSprayMesh, FVector::ZeroVector, FRotator::ZeroRotator, 0.f, false);
	UndertraySparksPool.StepSimulationAndCommit(UndertraySparksMesh, FVector::ZeroVector, 0.f, false);
	if (bSprayNiagaraActive && SprayDropletNiagaraComp)
	{
		SprayDropletNiagaraComp->DeactivateImmediate();
		SprayDropletNiagaraComp->SetVisibility(false, false);
		SprayDropletNiagaraComp->SetComponentTickEnabled(false);
		bSprayNiagaraActive = false;
	}
}

void ATourTireEffectsManager::SetEffectsEnabled(bool bEnabled)
{
	if (bEffectsEnabled == bEnabled)
	{
		return;
	}
	bEffectsEnabled = bEnabled;
	if (SkidmarkMesh)
	{
		SkidmarkMesh->SetVisibility(bEnabled, false);
	}
	if (SmokeMesh)
	{
		SmokeMesh->SetVisibility(bEnabled, false);
	}
	if (WetSprayMesh)
	{
		WetSprayMesh->SetVisibility(bEnabled, false);
	}
	if (UndertraySparksMesh)
	{
		UndertraySparksMesh->SetVisibility(bEnabled, false);
	}
	if (!bEnabled)
	{
		SkidmarkPool.CommitToMesh(SkidmarkMesh, SkidmarkMID, false);
		SmokePool.StepSimulationAndCommit(SmokeMesh, FVector::ZeroVector, FRotator::ZeroRotator, 0.f, false);
		WetSprayPool.StepSimulationAndCommit(WetSprayMesh, FVector::ZeroVector, FRotator::ZeroRotator, 0.f, false);
		UndertraySparksPool.StepSimulationAndCommit(UndertraySparksMesh, FVector::ZeroVector, 0.f, false);
		if (bSprayNiagaraActive && SprayDropletNiagaraComp)
		{
			SprayDropletNiagaraComp->DeactivateImmediate();
			SprayDropletNiagaraComp->SetVisibility(false, false);
			SprayDropletNiagaraComp->SetComponentTickEnabled(false);
			bSprayNiagaraActive = false;
		}
	}
}

void ATourTireEffectsManager::ApplyQualityBudget(TourSettings::EQualityPreset Quality)
{
	if (AppliedQuality == Quality && bInitialized)
	{
		return;
	}
	AppliedQuality = Quality;
	const TourTireEffects::FQualityBudget Budget = TourTireEffects::ResolveQualityBudget(Quality);
	SkidmarkPool.SetActiveQuadBudget(Budget.MaxSkidQuads);
	SmokePool.SetActivePuffBudget(Budget.MaxSmokePuffs);
	WetSprayPool.SetActivePuffBudget(Budget.MaxWetSprayPuffs);
}

void ATourTireEffectsManager::StepCar(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
	bool bIsFocusCar, float DistanceToCameraCm, float DeltaSeconds)
{
	if (!bInitialized)
	{
		InitializeEffects();
	}
	if (!bEffectsEnabled)
	{
		return;
	}
	SkidmarkPool.StepCar(CarId, Wheels, bIsFocusCar, DistanceToCameraCm, DeltaSeconds);
	SmokePool.StepCar(CarId, Wheels, bIsFocusCar, DistanceToCameraCm, DeltaSeconds);
}

void ATourTireEffectsManager::StepCarWetSpray(uint32 CarId, const TourSlip::FWheelSlipVfxAudioState (&Wheels)[4],
	bool bIsFocusCar, float DistanceToCameraCm, float CameraFovDeg,
	const float (&LocalWetness)[4], const float (&LocalPuddleNorm)[4], const float (&LocalDryLine)[4],
	bool bRainLightTint, float DeltaSeconds, float RearRedLightDrive,
	const TourTireEffects::FWetSprayPackQuota& PackQuota,
	float RainStrobeDrive)
{
	if (!bInitialized)
	{
		InitializeEffects();
	}
	if (!bEffectsEnabled)
	{
		return;
	}
	WetSprayPool.StepCar(CarId, Wheels, bIsFocusCar, DistanceToCameraCm, CameraFovDeg,
		LocalWetness, LocalPuddleNorm, LocalDryLine, bRainLightTint, DeltaSeconds, RearRedLightDrive, PackQuota, RainStrobeDrive);
}

void ATourTireEffectsManager::StepCarUndertraySparks(uint32 CarId,
	const TourTireEffects::FUndertrayBottomingSample& Sample,
	float DistanceToCameraCm, float DeltaSeconds)
{
	if (!bInitialized)
	{
		InitializeEffects();
	}
	if (!bEffectsEnabled)
	{
		return;
	}
	UndertraySparksPool.StepCar(CarId, Sample, DistanceToCameraCm, DeltaSeconds);
}

void ATourTireEffectsManager::SetWetSprayAdaptivePackPoolCap(int32 PackPoolCap)
{
	WetSprayPool.SetAdaptivePackPoolCap(PackPoolCap);
}

void ATourTireEffectsManager::SetWetSprayRibbonOnlyRuntime(bool bRibbonOnly)
{
	WetSprayPool.SetRibbonOnlyRuntime(bRibbonOnly);
	// Always suppress legacy 16 Hz lockstep SmokePool wet-spray puffs whenever dedicated wet spray / GPU wake tunnel handles rain.
	SmokePool.SetSuppressLegacyWetSpray(true);
}

void ATourTireEffectsManager::PushWetSprayRearLamps(TArrayView<const TourTireEffects::FWetSprayRearLampSample> Lamps)
{
	using namespace TourTireEffects::Constants;
	if (!WetSprayMID)
	{
		return;
	}
	const bool bHasAny = !Lamps.IsEmpty();
	if (!bHasAny && !bWetSprayRearLampsActive)
	{
		return;
	}
	bWetSprayRearLampsActive = bHasAny;
	static const FName PosNames[MaxSprayRearLampCars] = {
		TEXT("RearLampPos0"), TEXT("RearLampPos1"), TEXT("RearLampPos2"), TEXT("RearLampPos3")
	};
	static const FName DirNames[MaxSprayRearLampCars] = {
		TEXT("RearLampDir0"), TEXT("RearLampDir1"), TEXT("RearLampDir2"), TEXT("RearLampDir3")
	};
	for (int32 K = 0; K < MaxSprayRearLampCars; ++K)
	{
		if (K < Lamps.Num() && Lamps[K].RubyPower > 1.e-3f)
		{
			const TourTireEffects::FWetSprayRearLampSample& L = Lamps[K];
			WetSprayMID->SetVectorParameterValue(PosNames[K],
				FLinearColor(float(L.RearLampPosCm.X), float(L.RearLampPosCm.Y), float(L.RearLampPosCm.Z), L.RubyPower));
			WetSprayMID->SetVectorParameterValue(DirNames[K],
				FLinearColor(float(L.RearDir.X), float(L.RearDir.Y), float(L.RearDir.Z), L.HalfWidthCm));
		}
		else
		{
			WetSprayMID->SetVectorParameterValue(PosNames[K], FLinearColor(0.f, 0.f, -50000.f, 0.f));
			WetSprayMID->SetVectorParameterValue(DirNames[K], FLinearColor(-1.f, 0.f, 0.f, 58.f));
		}
	}
}

void ATourTireEffectsManager::UpdateGpuSprayDroplets(const FVector& CameraPosCm, float CameraFovDeg,
	const FVector3f& WindVelocityMps, const FLinearColor& SunAndSkyTint,
	TArrayView<const TourTireEffects::FWetSprayGpuCarSample> Cars, bool bWantActive,
	const FVector& CameraFwd)
{
	using namespace TourTireEffects::Constants;
	if (!SprayDropletNiagaraComp)
	{
		return;
	}
	const bool bAllowByQuality = (AppliedQuality != TourSettings::EQualityPreset::Low);
	const bool bActivate = bEffectsEnabled && bWantActive && bAllowByQuality && !Cars.IsEmpty();

	if (!bSprayNiagaraInitialized && bActivate)
	{
		bSprayNiagaraInitialized = true;
		SprayDropletNiagaraSystem = LoadObject<UNiagaraSystem>(nullptr, SprayDropletNiagaraPath);
		if (SprayDropletNiagaraSystem)
		{
			SprayDropletNiagaraComp->SetAsset(SprayDropletNiagaraSystem);
		}
	}

	if (!bActivate || !SprayDropletNiagaraSystem)
	{
		if (bSprayNiagaraActive)
		{
			SprayDropletNiagaraComp->DeactivateImmediate();
			SprayDropletNiagaraComp->SetVisibility(false, false);
			SprayDropletNiagaraComp->SetComponentTickEnabled(false);
			bSprayNiagaraActive = false;
		}
		return;
	}

	SprayDropletNiagaraComp->SetWorldLocation(CameraPosCm);
	if (!bSprayNiagaraActive)
	{
		SprayDropletNiagaraComp->SetComponentTickEnabled(true);
		SprayDropletNiagaraComp->SetVisibility(true, false);
		SprayDropletNiagaraComp->Activate(true);
		bSprayNiagaraActive = true;
	}

	const float FovScale = FMath::Clamp(CameraFovDeg / 75.0f, 0.25f, 1.35f);
	const float QualityRateScale = (AppliedQuality == TourSettings::EQualityPreset::Medium) ? 0.55f
		: ((AppliedQuality == TourSettings::EQualityPreset::High) ? 0.78f : 1.0f);

	float MaxWetDrive = 0.0f;
	float MaxVortexDrive = 0.0f;
	for (const TourTireEffects::FWetSprayGpuCarSample& C : Cars)
	{
		const float Spd01 = FMath::Pow(FMath::Clamp((C.SpeedCmS - 800.0f) / 4600.0f, 0.0f, 1.25f), 1.35f);
		const float Vort01 = FMath::Pow(FMath::Clamp((C.SpeedCmS - 1100.0f) / 4500.0f, 0.0f, 1.25f), 1.45f);
		const float WetPud = C.WetIntensity * (1.0f + 0.45f * C.PuddleNorm);
		MaxWetDrive = FMath::Max(MaxWetDrive, WetPud * Spd01);
		MaxVortexDrive = FMath::Max(MaxVortexDrive, WetPud * Vort01);
	}

	// Route B 3-Emitter Pure GPU Volumetric Wake Tunnel (~12,500 steady-state GPU particles, +0.00 MB RT Pool):
	//   RoosterCoreMist (2500/s * 2.1s ~ 5,250) + DiffuserVortexPlume (1850/s * 2.6s ~ 4,810) + FineAtomizedSpray (9500/s * 0.28s ~ 2,660)
	const float RoosterRate = 2500.0f * FMath::Clamp(MaxWetDrive, 0.0f, 1.15f) * QualityRateScale;
	const float VortexRate  = 1850.0f * FMath::Clamp(MaxVortexDrive, 0.0f, 1.15f) * QualityRateScale;
	const float DropletRate = 9500.0f * FMath::Clamp(MaxWetDrive, 0.0f, 1.0f) * QualityRateScale;
	const float Car0IsFocus = (!Cars.IsEmpty() && Cars[0].bIsFocusCar) ? 1.0f : 0.0f;

	SprayDropletNiagaraComp->SetVariableVec3(TEXT("User.CameraPos"), CameraPosCm);
	SprayDropletNiagaraComp->SetVariableVec3(TEXT("User.CameraFwd"), CameraFwd.GetSafeNormal(1e-4, FVector::ForwardVector));
	SprayDropletNiagaraComp->SetVariableFloat(TEXT("User.CameraFovScale"), FovScale);
	SprayDropletNiagaraComp->SetVariableFloat(TEXT("User.Car0IsFocus"), Car0IsFocus);
	SprayDropletNiagaraComp->SetVariableVec3(TEXT("User.WindVelocity"), FVector(WindVelocityMps) * 100.0);
	SprayDropletNiagaraComp->SetVariableLinearColor(TEXT("User.SunAndSkyTint"), SunAndSkyTint);
	SprayDropletNiagaraComp->SetVariableFloat(TEXT("User.SpawnRateRooster"), RoosterRate);
	SprayDropletNiagaraComp->SetVariableFloat(TEXT("User.SpawnRateVortex"), VortexRate);
	SprayDropletNiagaraComp->SetVariableFloat(TEXT("User.SpawnRateDroplets"), DropletRate);

	static const FName RearLNames[MaxSprayRearLampCars]  = { TEXT("User.Car0RearL"),  TEXT("User.Car1RearL"),  TEXT("User.Car2RearL"),  TEXT("User.Car3RearL") };
	static const FName RearRNames[MaxSprayRearLampCars]  = { TEXT("User.Car0RearR"),  TEXT("User.Car1RearR"),  TEXT("User.Car2RearR"),  TEXT("User.Car3RearR") };
	static const FName FrontLNames[MaxSprayRearLampCars] = { TEXT("User.Car0FrontL"), TEXT("User.Car1FrontL"), TEXT("User.Car2FrontL"), TEXT("User.Car3FrontL") };
	static const FName FrontRNames[MaxSprayRearLampCars] = { TEXT("User.Car0FrontR"), TEXT("User.Car1FrontR"), TEXT("User.Car2FrontR"), TEXT("User.Car3FrontR") };
	static const FName FwdNames[MaxSprayRearLampCars]    = { TEXT("User.Car0Fwd"),    TEXT("User.Car1Fwd"),    TEXT("User.Car2Fwd"),    TEXT("User.Car3Fwd") };
	static const FName RightNames[MaxSprayRearLampCars]  = { TEXT("User.Car0Right"),  TEXT("User.Car1Right"),  TEXT("User.Car2Right"),  TEXT("User.Car3Right") };
	static const FName ParamNames[MaxSprayRearLampCars]  = { TEXT("User.Car0Params"), TEXT("User.Car1Params"), TEXT("User.Car2Params"), TEXT("User.Car3Params") };

	for (int32 K = 0; K < MaxSprayRearLampCars; ++K)
	{
		if (K < Cars.Num())
		{
			const TourTireEffects::FWetSprayGpuCarSample& C = Cars[K];
			SprayDropletNiagaraComp->SetVariableVec3(RearLNames[K], C.RearLeftCm);
			SprayDropletNiagaraComp->SetVariableVec3(RearRNames[K], C.RearRightCm);
			SprayDropletNiagaraComp->SetVariableVec3(FrontLNames[K], C.FrontLeftCm);
			SprayDropletNiagaraComp->SetVariableVec3(FrontRNames[K], C.FrontRightCm);
			SprayDropletNiagaraComp->SetVariableVec3(FwdNames[K], C.CarFwd);
			SprayDropletNiagaraComp->SetVariableVec3(RightNames[K], C.CarRight);
			SprayDropletNiagaraComp->SetVariableLinearColor(ParamNames[K],
				FLinearColor(C.SpeedCmS, C.WetIntensity, C.PuddleNorm, C.RubyPower));
		}
		else
		{
			SprayDropletNiagaraComp->SetVariableVec3(RearLNames[K], FVector(0.0, 0.0, -50000.0));
			SprayDropletNiagaraComp->SetVariableVec3(RearRNames[K], FVector(0.0, 0.0, -50000.0));
			SprayDropletNiagaraComp->SetVariableVec3(FrontLNames[K], FVector(0.0, 0.0, -50000.0));
			SprayDropletNiagaraComp->SetVariableVec3(FrontRNames[K], FVector(0.0, 0.0, -50000.0));
			SprayDropletNiagaraComp->SetVariableVec3(FwdNames[K], FVector::ForwardVector);
			SprayDropletNiagaraComp->SetVariableVec3(RightNames[K], FVector::RightVector);
			SprayDropletNiagaraComp->SetVariableLinearColor(ParamNames[K], FLinearColor(0.f, 0.f, 0.f, 0.f));
		}
	}
}

void ATourTireEffectsManager::CommitFrame(const FVector& CameraPosCm, const FRotator& CameraRot, float DeltaSeconds,
	const FVector3f& WindVelocityMps)
{
	if (!bInitialized)
	{
		InitializeEffects();
	}
	if (SmokeMID && SmokeMesh && SmokeMesh->GetMaterial(0) != SmokeMID)
	{
		SmokeMesh->SetMaterial(0, SmokeMID);
	}
	if (WetSprayMID && WetSprayMesh && WetSprayMesh->GetMaterial(0) != WetSprayMID)
	{
		WetSprayMesh->SetMaterial(0, WetSprayMID);
	}
	if (UndertraySparksMID && UndertraySparksMesh && UndertraySparksMesh->GetMaterial(0) != UndertraySparksMID)
	{
		UndertraySparksMesh->SetMaterial(0, UndertraySparksMID);
	}
	SkidmarkPool.CommitToMesh(SkidmarkMesh, SkidmarkMID, bEffectsEnabled);
	SmokePool.StepSimulationAndCommit(SmokeMesh, CameraPosCm, CameraRot, DeltaSeconds, bEffectsEnabled);
	WetSprayPool.StepSimulationAndCommit(WetSprayMesh, CameraPosCm, CameraRot, DeltaSeconds, bEffectsEnabled, WindVelocityMps);
	UndertraySparksPool.StepSimulationAndCommit(UndertraySparksMesh, CameraPosCm, DeltaSeconds, bEffectsEnabled);
}

// ============================================================================
// UTourTireEffectsSubsystem
// ============================================================================

bool UTourTireEffectsSubsystem::ShouldCreateSubsystem(UObject* Outer) const
{
	if (!Super::ShouldCreateSubsystem(Outer))
	{
		return false;
	}
	const UWorld* World = Cast<UWorld>(Outer);
	return World && World->IsGameWorld();
}

void UTourTireEffectsSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	bWasInMenu = false;
}

void UTourTireEffectsSubsystem::Deinitialize()
{
	if (IsValid(Manager))
	{
		Manager->Destroy();
	}
	Manager = nullptr;
	CachedCarBodies.Reset();
	AttachedActorsScratch.Reset();
	Super::Deinitialize();
}

TStatId UTourTireEffectsSubsystem::GetStatId() const
{
	RETURN_QUICK_DECLARE_CYCLE_STAT(UTourTireEffectsSubsystem, STATGROUP_Tickables);
}

ATourTireEffectsManager* UTourTireEffectsSubsystem::EnsureManager()
{
	if (IsValid(Manager))
	{
		return Manager.Get();
	}
	UWorld* World = GetWorld();
	if (!World)
	{
		return nullptr;
	}
	FActorSpawnParameters Params;
	Params.ObjectFlags |= RF_Transient;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	Manager = World->SpawnActor<ATourTireEffectsManager>(ATourTireEffectsManager::StaticClass(), FTransform::Identity, Params);
	if (Manager)
	{
		Manager->InitializeEffects();
	}
	return Manager.Get();
}

void UTourTireEffectsSubsystem::Tick(float DeltaTime)
{
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}

	const bool bCvarOn = TourTireEffects::IsTireEffectsCVarEnabled();
	if (!bCvarOn)
	{
		if (IsValid(Manager))
		{
			Manager->SetEffectsEnabled(false);
		}
		return;
	}

	// Collect active ATourDriver cars without heap allocations (<= 8 cars on grid).
	ATourDriver* Drivers[TourTireEffects::Constants::MaxTrackedCars] = {};
	int32 DriverCount = 0;
	ATourDriver* PrimaryDriver = nullptr;

	for (TActorIterator<ATourDriver> It(World); It; ++It)
	{
		ATourDriver* D = *It;
		if (!IsValid(D))
		{
			continue;
		}
		if (!D->IsParticipantCar() && !PrimaryDriver)
		{
			PrimaryDriver = D;
		}
		if (DriverCount < TourTireEffects::Constants::MaxTrackedCars)
		{
			Drivers[DriverCount++] = D;
		}
	}

	if (DriverCount == 0)
	{
		return;
	}

	// Keep Showroom / Main Menu 100% clean and clear stale track marks on return to menu.
	const bool bInMenu = PrimaryDriver && PrimaryDriver->IsInMenu();
	if (bInMenu)
	{
		if (!bWasInMenu && IsValid(Manager))
		{
			Manager->ResetEffects();
			Manager->SetEffectsEnabled(false);
		}
		bWasInMenu = true;
		return;
	}

	if (PrimaryDriver && PrimaryDriver->IsPauseWorldActive())
	{
		return;
	}

	ATourTireEffectsManager* Mgr = EnsureManager();
	if (!Mgr)
	{
		return;
	}

	if (bWasInMenu)
	{
		Mgr->ResetEffects();
		bWasInMenu = false;
	}

	Mgr->SetEffectsEnabled(true);
	if (PrimaryDriver)
	{
		Mgr->ApplyQualityBudget(PrimaryDriver->Settings.Quality);
	}
	Mgr->SyncSunLighting(World);

	const ATourDriver* FocusCar = PrimaryDriver ? PrimaryDriver->GetFocusedCar() : Drivers[0];
	FVector CamPos = FocusCar ? FocusCar->GetActorLocation() : Drivers[0]->GetActorLocation();
	FRotator CamRot = FocusCar ? FocusCar->GetActorRotation() : FRotator::ZeroRotator;
	float CamFovDeg = 75.0f;
	if (const APlayerController* PC = World->GetFirstPlayerController())
	{
		if (PC->PlayerCameraManager)
		{
			CamPos = PC->PlayerCameraManager->GetCameraLocation();
			CamRot = PC->PlayerCameraManager->GetCameraRotation();
			CamFovDeg = FMath::Clamp(PC->PlayerCameraManager->GetFOVAngle(), 24.0f, 110.0f);
		}
	}

	const UTourWeatherSubsystem* WxSub = World->GetSubsystem<UTourWeatherSubsystem>();
	const float GlobalWet = WxSub ? WxSub->GetVisualState().GlobalWetness : 0.0f;
	const float GlobalPuddle = WxSub ? WxSub->GetVisualState().GlobalPuddleLevel : 0.0f;
	const bool bRainLightTint = WxSub && (WxSub->GetVisualState().RainLightActive > 0.5f);
	const ATourTrack* Track = PrimaryDriver ? PrimaryDriver->GetActiveTrackActor() : nullptr;
	const TSharedPtr<const TourWetness::FTourWetnessSnapshot> WetSnap = Track ? Track->GetWetnessSnapshot() : nullptr;
	const bool bHasWetSnap = WetSnap.IsValid() && WetSnap->IsWetActive();
	const bool bHasRoute = PrimaryDriver && (PrimaryDriver->Route.Length > 100.0);
	const TSharedPtr<const TourCircuit::FTourCircuitSurvey> Survey = Track ? TSharedPtr<const TourCircuit::FTourCircuitSurvey>(Track->GetSurvey()) : nullptr;

	// P1.3-A3: Pre-rank rivals inside the 45 m forward frustum cone so congested 6-8 car launches
	// keep 100% full spray on the focus car + nearest 1-2 forward rivals while curbing distant pack overdraw.
	const FVector CamForward = CamRot.Vector().GetSafeNormal(1e-4, FVector::ForwardVector);
	int32 ForwardRivalRank[TourTireEffects::Constants::MaxTrackedCars];
	bool bRivalBehindCam[TourTireEffects::Constants::MaxTrackedCars];
	struct FForwardRivalSort { int32 Index = 0; float DistCm = 0.f; };
	TArray<FForwardRivalSort, TInlineAllocator<TourTireEffects::Constants::MaxTrackedCars>> ForwardRivals;
	for (int32 I = 0; I < DriverCount; ++I)
	{
		ForwardRivalRank[I] = INDEX_NONE;
		bRivalBehindCam[I] = false;
		const ATourDriver* D = Drivers[I];
		if (D == FocusCar) continue;
		const FVector ToCar = D->GetActorLocation() - CamPos;
		const float DistCm = float(ToCar.Size());
		const float FwdDot = (DistCm > 1.0f) ? float(FVector::DotProduct(ToCar / double(DistCm), CamForward)) : 1.0f;
		if (FwdDot < TourTireEffects::Constants::WetSprayBackCullMaxDot && DistCm > TourTireEffects::Constants::WetSprayBackCullDistCm)
		{
			bRivalBehindCam[I] = true;
		}
		else if (DistCm <= TourTireEffects::Constants::WetSprayFrustumAheadDistCm && FwdDot >= TourTireEffects::Constants::WetSprayFrustumMinAheadDot)
		{
			ForwardRivals.Add({ I, DistCm });
		}
	}
	ForwardRivals.Sort([](const FForwardRivalSort& A, const FForwardRivalSort& B) { return A.DistCm < B.DistCm; });
	for (int32 Rank = 0; Rank < ForwardRivals.Num(); ++Rank)
	{
		ForwardRivalRank[ForwardRivals[Rank].Index] = Rank;
	}
	const int32 BaseWetSprayBudget = Mgr->GetWetSprayPool().GetActivePuffBudget();
	const int32 PackPoolCap = TourTireEffects::EvaluateWetSprayPackQuota(
		true, ForwardRivals.Num(), INDEX_NONE, false, BaseWetSprayBudget).EffectivePoolCap;
	Mgr->SetWetSprayAdaptivePackPoolCap(PackPoolCap);
	const bool bUseGpuWakeTunnel = !FParse::Param(FCommandLine::Get(), TEXT("TourStability"))
		&& (!PrimaryDriver || PrimaryDriver->Settings.Quality != TourSettings::EQualityPreset::Low);
	Mgr->SetWetSprayRibbonOnlyRuntime(bUseGpuWakeTunnel);

	// Route B-v3: Collect up to 4 nearest wet moving cars for live 3D analytical rear-lamp scattering & GPU droplets.
	struct FCandidateSprayCar
	{
		float SortKey = 0.f;
		TourTireEffects::FWetSprayRearLampSample Lamp;
		TourTireEffects::FWetSprayGpuCarSample Gpu;
	};
	TArray<FCandidateSprayCar, TInlineAllocator<TourTireEffects::Constants::MaxTrackedCars>> WetCarCandidates;
	const bool bRenderStabilityFrozen = FParse::Param(FCommandLine::Get(), TEXT("TourStability"));

	for (int32 I = 0; I < DriverCount; ++I)
	{
		ATourDriver* D = Drivers[I];
		const bool bIsFocus = (D == FocusCar);
		const float DistCm = float(FVector::Dist(D->GetActorLocation(), CamPos));
		Mgr->StepCar(D->GetUniqueID(), D->WheelSlipState, bIsFocus, DistCm, DeltaTime);

		ATourCarBody* AttachedCarBody = nullptr;
		{
			const uint32 DriverUid = D->GetUniqueID();
			if (TWeakObjectPtr<ATourCarBody>* CachedBody = CachedCarBodies.Find(DriverUid); CachedBody && CachedBody->IsValid())
			{
				AttachedCarBody = CachedBody->Get();
			}
			else
			{
				AttachedActorsScratch.Reset();
				D->GetAttachedActors(AttachedActorsScratch, true, false);
				for (AActor* Child : AttachedActorsScratch)
				{
					if (ATourCarBody* CarBody = Cast<ATourCarBody>(Child))
					{
						AttachedCarBody = CarBody;
						CachedCarBodies.Add(DriverUid, CarBody);
						break;
					}
				}
			}
		}

		// Dedicated 1-DC 512-pool wet tire spray: sample per-wheel wetness/puddle/dry-line field (0 cost when dry).
		if (bHasWetSnap || GlobalWet > 0.05f)
		{
			float WheelWet[4] = { GlobalWet, GlobalWet, GlobalWet, GlobalWet };
			float WheelPuddle[4] = { GlobalPuddle * 0.5f, GlobalPuddle * 0.5f, GlobalPuddle * 0.5f, GlobalPuddle * 0.5f };
			float WheelDryLine[4] = { 0.f, 0.f, 0.f, 0.f };
			if (bHasWetSnap && bHasRoute)
			{
				// Wave 2.2B (B1): Eliminate 32x/tick redundant Route.Project3D() + HalfWidthAtStationCm()
				// calls by reusing the car's already-projected Frenet frame from CarTrackStates (0 projections
				// in multi-car races, 1 car-center projection in solo mode) and offsetting each wheel locally.
				const FVector CarPos = D->GetActorLocation();
				const TourDrive::FRoute& RouteRef = PrimaryDriver->Route;
				const TArray<TourRace::FCarTrackState>& States = PrimaryDriver->GetCarTrackStates();
				const int32 CarIdx = D->GetDriverIdentity().CarIndex;
				double CarAlongCm = 0.0;
				double CarAcrossCm = 0.0;
				FVector2D RoadTan(1.0, 0.0);
				double HalfWCm = 750.0;
				bool bHaveCarFrame = false;

				if (States.IsValidIndex(CarIdx)
					&& States[CarIdx].CarIndex == CarIdx
					&& RouteRef.Points.IsValidIndex(D->LastRoadEdge)
					&& RouteRef.Points.IsValidIndex(D->LastRoadEdge + 1))
				{
					CarAlongCm = States[CarIdx].StationM * 100.0;
					CarAcrossCm = States[CarIdx].LateralM * 100.0;
					const FVector2D RawTan = (RouteRef.Points[D->LastRoadEdge + 1] - RouteRef.Points[D->LastRoadEdge]).GetSafeNormal(1.e-6);
					RoadTan = RawTan.IsNearlyZero() ? FVector2D(1.0, 0.0) : RawTan;
					HalfWCm = RouteRef.HalfWidthAtEdge(D->LastRoadEdge);
					bHaveCarFrame = true;
				}
				else if (TourTireEffects::IsFiniteVec(CarPos))
				{
					const TourDrive::FProjection CarProj = RouteRef.Project3D(CarPos, D->LastRoadEdge);
					RoadTan = CarProj.Tangent;
					const FVector2D Right2D(-RoadTan.Y, RoadTan.X);
					CarAlongCm = CarProj.Along;
					CarAcrossCm = FVector2D::DotProduct(FVector2D(CarPos.X, CarPos.Y) - CarProj.Point, Right2D);
					HalfWCm = RouteRef.HalfWidthAtEdge(CarProj.Edge);
					bHaveCarFrame = true;
				}

				if (bHaveCarFrame)
				{
					const FVector2D Right2D(-RoadTan.Y, RoadTan.X);
					for (int32 C = 0; C < 4; ++C)
					{
						const FVector WPos(D->WheelSlipState[C].ContactPointCm);
						if (D->WheelSlipState[C].bSupported != 0 && TourTireEffects::IsFiniteVec(WPos))
						{
							const FVector2D DeltaW(WPos.X - CarPos.X, WPos.Y - CarPos.Y);
							const double WheelAlongCm = CarAlongCm + FVector2D::DotProduct(DeltaW, RoadTan);
							const double WheelAcrossCm = CarAcrossCm + FVector2D::DotProduct(DeltaW, Right2D);
							const TourWetness::FTourWetnessSnapshot::FSample S = WetSnap->SampleFast(WheelAlongCm, WheelAcrossCm, HalfWCm);
							WheelWet[C] = S.SurfaceWetness;
							WheelPuddle[C] = FMath::Clamp(S.WaterDepthMm / TourWetness::MaxWaterDepthMm, 0.f, 1.f);
							WheelDryLine[C] = S.DryLineClearance;
						}
					}
				}
			}
			// Visuals 2.2B Wave 1: Strictly split outer brake-lamp crimson drive (active only when BrakeDrive > 0.05)
			// from central 4 Hz FIA rain-light strobe (GT3 only, strictly 0.0 during OFF half-cycle).
			const float BrakeDrive = FMath::Clamp(
				AttachedCarBody ? FMath::Max(AttachedCarBody->GetBrakeIntensity(), D->BrakeInput) : D->BrakeInput, 0.0f, 1.0f);
			const float BrakeRedDrive = (BrakeDrive > 0.05f) ? FMath::Clamp(BrakeDrive * 1.15f, 0.0f, 1.25f) : 0.0f;
			float RainStrobeDrive = 0.0f;
			if (bRainLightTint && WxSub && (!AttachedCarBody || AttachedCarBody->IsGT3()))
			{
				const float PhaseOff = AttachedCarBody ? FMath::Max(0.0f, AttachedCarBody->GetAppliedRainLightPhaseOffset()) : 0.0f;
				const float Cyc = FMath::Frac((WxSub->GetVisualState().WeatherTimeS + PhaseOff) * 4.0f);
				RainStrobeDrive = FMath::SmoothStep(0.0f, 0.06f, Cyc) * (1.0f - FMath::SmoothStep(0.40f, 0.48f, Cyc));
			}
			const TourTireEffects::FWetSprayPackQuota PackQuota = TourTireEffects::EvaluateWetSprayPackQuota(
				bIsFocus, ForwardRivals.Num(), ForwardRivalRank[I], bRivalBehindCam[I], BaseWetSprayBudget);
			Mgr->StepCarWetSpray(D->GetUniqueID(), D->WheelSlipState, bIsFocus, DistCm, CamFovDeg,
				WheelWet, WheelPuddle, WheelDryLine, bRainLightTint, DeltaTime, BrakeRedDrive, PackQuota, RainStrobeDrive);

			// Route B-v3: Populate live 3D rear-lamp emitter & GPU droplet kinematics (continuous idle ruby + brake + 4Hz strobe!)
			const float CarSpeedMps = FMath::Abs(D->WheelSlipState[2].RoadSpeedMps);
			const float EffMeanWet = 0.5f * (WheelWet[2] * (1.f - 0.85f * WheelDryLine[2]) + WheelWet[3] * (1.f - 0.85f * WheelDryLine[3]));
			const float MaxWheelPuddle = FMath::Max(
				FMath::Max(WheelPuddle[0] * (1.f - WheelDryLine[0]), WheelPuddle[1] * (1.f - WheelDryLine[1])),
				FMath::Max(WheelPuddle[2] * (1.f - WheelDryLine[2]), WheelPuddle[3] * (1.f - WheelDryLine[3])));
			if (EffMeanWet > 0.08f && !bRivalBehindCam[I] && DistCm < 15000.f)
			{
				const FVector CarPos = D->GetActorLocation();
				const FVector CarFwd = D->GetActorForwardVector().GetSafeNormal(1e-4, FVector::ForwardVector);
				const FVector CarRight = D->GetActorRightVector().GetSafeNormal(1e-4, FVector::RightVector);
				const FVector CarUp = D->GetActorUpVector().GetSafeNormal(1e-4, FVector::UpVector);
				// Continuous non-braking idle taillight ruby power + braking + 4 Hz FIA rain strobe
				// Focus car uses restrained own-spray backlight (0.34x) so Chase foreground plumes stay natural dark-slate
				// softly kissed by taillights, while rivals ahead glow with vivid volumetric ruby backscatter (0.85x)!
				const float IdleRuby = (bRainLightTint || GlobalWet > 0.15f) ? 0.54f : 0.0f;
				const float RawRubyPower = IdleRuby + BrakeRedDrive * 1.10f + RainStrobeDrive * 1.10f;
				const float LiveRubyPower = RawRubyPower * (bIsFocus ? 0.34f : 0.85f);

				FCandidateSprayCar Cand;
				Cand.SortKey = bIsFocus ? -1000.0f : DistCm;
				Cand.Lamp.RearLampPosCm = CarPos - CarFwd * 222.0 + CarUp * 34.0;
				Cand.Lamp.RearDir = -CarFwd;
				Cand.Lamp.RubyPower = LiveRubyPower;
				Cand.Lamp.HalfWidthCm = 58.0f;

				auto ResolveWheelPos = [&](int32 Corner, double DefX, double DefY) -> FVector
				{
					const FVector Raw(D->WheelSlipState[Corner].ContactPointCm);
					if (D->WheelSlipState[Corner].bSupported != 0 && TourTireEffects::IsFiniteVec(Raw))
					{
						return Raw;
					}
					return CarPos + CarFwd * DefX + CarRight * DefY - CarUp * 34.0;
				};
				Cand.Gpu.FrontLeftCm  = ResolveWheelPos(0,  140.0, -86.0);
				Cand.Gpu.FrontRightCm = ResolveWheelPos(1,  140.0,  86.0);
				Cand.Gpu.RearLeftCm   = ResolveWheelPos(2, -138.0, -88.0);
				Cand.Gpu.RearRightCm  = ResolveWheelPos(3, -138.0,  88.0);
				Cand.Gpu.CarFwd       = CarFwd;
				Cand.Gpu.CarRight     = CarRight;
				Cand.Gpu.SpeedCmS     = CarSpeedMps * 100.0f;
				Cand.Gpu.WetIntensity = FMath::Clamp(EffMeanWet, 0.0f, 1.0f);
				Cand.Gpu.PuddleNorm   = FMath::Clamp(MaxWheelPuddle, 0.0f, 1.0f);
				Cand.Gpu.RubyPower    = LiveRubyPower;
				Cand.Gpu.bIsFocusCar  = bIsFocus;
				WetCarCandidates.Add(Cand);
			}
		}

		// Mirror per-wheel physical WheelOmegaRad into ATourCarBody spin sheen whenever
		// Wave 1A slip telemetry is actively populated on this driver.
		bool bHasWheelOmegaTelemetry = false;
		float Omegas[4] = {};
		for (int32 Corner = 0; Corner < 4; ++Corner)
		{
			Omegas[Corner] = D->WheelSlipState[Corner].WheelOmegaRad;
			if (D->WheelSlipState[Corner].bSupported != 0 || FMath::Abs(Omegas[Corner]) > 0.01f)
			{
				bHasWheelOmegaTelemetry = true;
			}
		}
		if (bHasWheelOmegaTelemetry && AttachedCarBody)
		{
			AttachedCarBody->SetWheelSpinSpeeds(Omegas);
		}

		// Visuals 3.1B: Physically gated dry-tarmac FIA GT3 titanium undertray sparks (read-only physics consumption,
		// zero physics modification, strictly 0 in Showroom / Rain / SU7 / < 35 m/s / normal flat driving).
		if (D->IsGT3() && GlobalWet <= TourTireEffects::Constants::SparkMaxGlobalWetness)
		{
			if (const FTourContactSim* Sim = D->GetContactSimReadOnly())
			{
				const float SpeedMps = float(FMath::Abs(D->Speed) / 3.6);
				if (SpeedMps >= TourTireEffects::Constants::SparkMinSpeedMps)
				{
					TourTireEffects::FUndertrayBottomingSample SparkSample;
					SparkSample.bIsGt3 = true;
					SparkSample.bShowroomOrFrozen = false;
					SparkSample.SpeedMps = SpeedMps;
					SparkSample.GlobalWetness = GlobalWet;
					SparkSample.FloorContactForceN = float(FMath::Max(0.0, Sim->Ledger.Floor.Z));
					SparkSample.CarForward = D->GetActorForwardVector();
					SparkSample.CarRight = D->GetActorRightVector();

					FVector BestOrigin = D->GetActorLocation() + FVector(0.0, 0.0, -45.0);
					FVector BestNormal = FVector::UpVector;
					FVector VelCmS = SparkSample.CarForward * double(SpeedMps * 100.0f);
					int32 DryHardCount = 0;
					double BestBumpN = 0.0;
					double BestTravelM = -1.0;
					FVector OriginSum = FVector::ZeroVector;
					for (int32 C = 0; C < 4; ++C)
					{
						const TourSlip::FWheelSlipVfxAudioState& W = D->WheelSlipState[C];
						const bool bHardDry = (W.bSupported != 0) &&
							(W.SurfaceKind == TourSlip::ESurfaceKind::DryAsphalt
								|| W.SurfaceKind == TourSlip::ESurfaceKind::Kerb
								|| W.SurfaceKind == TourSlip::ESurfaceKind::PavedRunoff
								|| W.SurfaceKind == TourSlip::ESurfaceKind::PaintedLine);
						if (!bHardDry) continue;
						++DryHardCount;
						const FVector WPos(W.ContactPointCm);
						if (TourTireEffects::IsFiniteVec(WPos))
						{
							OriginSum += WPos;
						}
						if (TourTireEffects::IsFiniteVec(FVector(W.WheelVelWorldMps)))
						{
							VelCmS = FVector(W.WheelVelWorldMps) * 100.0;
						}
						const double BumpN = Sim->Patches[C].BumpStopN;
						const double TravM = Sim->Patches[C].TravelM;
						if (BumpN > BestBumpN)
						{
							BestBumpN = BumpN;
							if (TourTireEffects::IsFiniteVec(WPos))
							{
								BestOrigin = WPos;
								BestNormal = FVector(W.ContactNormal).GetSafeNormal(1.e-4, FVector::UpVector);
							}
						}
						if (TravM > BestTravelM)
						{
							BestTravelM = TravM;
						}
					}
					if (DryHardCount > 0)
					{
						SparkSample.bOnDryHardSurface = true;
						SparkSample.MaxBumpStopN = float(BestBumpN);
						SparkSample.MaxCompressionTravelM = float(BestTravelM);
						if (SparkSample.FloorContactForceN >= TourTireEffects::Constants::SparkFloorForceOnsetN && !OriginSum.IsNearlyZero())
						{
							BestOrigin = OriginSum / double(DryHardCount);
						}
						SparkSample.OriginWorldCm = BestOrigin + BestNormal * 3.5;
						SparkSample.SurfaceNormal = BestNormal;
						SparkSample.CarVelocityCmS = VelCmS;
						Mgr->StepCarUndertraySparks(D->GetUniqueID(), SparkSample, DistCm, DeltaTime);
					}
				}
			}
		}
	}

#if WITH_DEV_AUTOMATION_TESTS
	// Deterministic offscreen 1080p visual proof showcase (-TourTireVfxShot=<OutDir>).
	// Completely inactive during normal gameplay; only fires when explicitly requested via CLI.
	if (!bVfxShotChecked)
	{
		bVfxShotChecked = true;
		FString DirArg;
		if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourTireVfxShot="), DirArg, false) && !DirArg.IsEmpty())
		{
			bVfxShotActive = true;
			VfxShotOutDir = FPaths::IsRelative(DirArg) ? (FPaths::ProjectDir() / DirArg) : DirArg;
			IFileManager::Get().MakeDirectory(*VfxShotOutDir, true);
			VfxShotStage = 0;
			VfxShotStageFrames = 0;
		}
	}

	if (bVfxShotActive && FocusCar)
	{
		++VfxShotStageFrames;
		if (VfxShotStage == 0)
		{
			// Trigger 1-frame warmup of both M_DynamicSkidmark and M_TireSmokePlume on frame 1 so async
			// shader compilation completes before Stage 1, then wait for shaders & +0.32 EV exposure to settle.
			if (VfxShotStageFrames == 1)
			{
				const FVector WarmPos = FocusCar->GetActorLocation() + FVector(0.0, 0.0, -34.0);
				for (int32 WarmStep = 0; WarmStep < 4; ++WarmStep)
				{
					TourSlip::FWheelSlipVfxAudioState WarmWheels[4];
					for (int32 C = 0; C < 4; ++C)
					{
						WarmWheels[C].ContactPointCm = FVector3f(WarmPos + FVector(double(WarmStep) * 35.0, (C % 2) ? 80.0 : -80.0, 0.0));
						WarmWheels[C].ContactNormal = FVector3f(0.f, 0.f, 1.f);
						WarmWheels[C].WheelLongAxis = FVector3f(1.f, 0.f, 0.f);
						WarmWheels[C].RoadSpeedMps = 35.f;
						WarmWheels[C].WheelRadiusM = 0.340f;
						WarmWheels[C].TireWidthM = 0.325f;
						WarmWheels[C].FzN = 3600.f;
						WarmWheels[C].LockupIntensity = 0.90f;
						WarmWheels[C].bLocked = 1u;
						WarmWheels[C].bSupported = 1u;
						WarmWheels[C].SurfaceKind = TourSlip::ESurfaceKind::DryAsphalt;
					}
					Mgr->StepCar(9000u, WarmWheels, true, 480.f, 0.04f);
					Mgr->CommitFrame(CamPos, CamRot, 0.04f);
				}
			}
			else if (VfxShotStageFrames == 3)
			{
				Mgr->ResetEffects();
			}
			Mgr->CommitFrame(CamPos, CamRot, DeltaTime);
			const bool bShadersBusy = (GShaderCompilingManager && GShaderCompilingManager->IsCompiling());
			if (!bShadersBusy && VfxShotStageFrames >= 55)
			{
				VfxShotStage = 1;
				VfxShotStageFrames = 0;
			}
			return;
		}

		// Anchor synthetic tire trajectories directly onto the live grounded car's 4 contact patches.
		const FTransform CarXf = FocusCar->GetActorTransform();
		const FVector CarFwd = CarXf.GetUnitAxis(EAxis::X).GetSafeNormal();
		const FVector CarRight = CarXf.GetUnitAxis(EAxis::Y).GetSafeNormal();
		FVector BaseContacts[4];
		FVector BaseNormals[4];
		float TireWidths[4] = { 0.305f, 0.305f, 0.325f, 0.325f };
		static constexpr double FallbackX[4] = { 140.0, 140.0, -140.0, -140.0 };
		static constexpr double FallbackY[4] = { -85.0,  85.0,  -85.0,   85.0 };
		for (int32 C = 0; C < 4; ++C)
		{
			const TourSlip::FWheelSlipVfxAudioState& LiveW = FocusCar->WheelSlipState[C];
			if (LiveW.bSupported != 0 && TourTireEffects::IsFiniteVec(FVector(LiveW.ContactPointCm)))
			{
				BaseContacts[C] = FVector(LiveW.ContactPointCm);
				BaseNormals[C] = FVector(LiveW.ContactNormal).GetSafeNormal(1e-4, FVector::UpVector);
				if (LiveW.TireWidthM > 0.15f) TireWidths[C] = LiveW.TireWidthM;
			}
			else
			{
				BaseContacts[C] = CarXf.TransformPosition(FVector(FallbackX[C], FallbackY[C], -34.0));
				BaseNormals[C] = FVector::UpVector;
			}
		}

		struct FVfxShowcaseSpec
		{
			const TCHAR* FileName;
			const TCHAR* Label;
			float DurationS;
			float PathLenCm;
			float ArcLatCm;
			float RoadSpeedMps;
			float DriftI;
			float LockupI;
			float BurnoutI;
			float SlipPowerW;
			float VSlipTotalMps;
			float TFlashC;
			uint8 bLocked;
			bool bRearOnly;
		};
		static constexpr FVfxShowcaseSpec Specs[] = {
			// Stage 1: Mild/moderate cornering slide -> clear dark curved skidmarks, STRICTLY 0 white smoke!
			{ TEXT("01-mild-slide-skidmarks-only.png"), TEXT("MildSlide"),
			  0.60f, 1450.f, 95.f, 24.f, 0.38f, 0.f, 0.f, 11000.f, 3.2f, 92.f, 0u, false },
			// Stage 2: Hard braking lockup -> crisp dark twin lockup stripes + compact cool bluish-grey puff!
			{ TEXT("02-braking-lockup-compact-puff.png"), TEXT("BrakingLockup"),
			  0.15f, 1200.f, 0.f, 35.f, 0.f, 0.90f, 0.f, 36000.f, 12.f, 118.f, 1u, false },
			// Stage 3: Sustained high-angle drift -> deep curved skidmarks + translucent wispy wake-hugging smoke!
			{ TEXT("03-sustained-drift-wispy-smoke.png"), TEXT("SustainedDrift"),
			  0.85f, 1550.f, 130.f, 22.f, 0.85f, 0.f, 0.f, 32000.f, 7.8f, 134.f, 0u, false },
			// Stage 4: Standing burnout -> dark twin stripes + rich cool bluish-grey velocity-swept burnout smoke!
			{ TEXT("04-standing-burnout-plume.png"), TEXT("StandingBurnout"),
			  0.85f, 1100.f, 0.f, 4.5f, 0.f, 0.f, 0.95f, 55000.f, 20.f, 142.f, 0u, true },
		};

		const int32 SpecIdx = VfxShotStage - 1;
		if (SpecIdx >= UE_ARRAY_COUNT(Specs))
		{
			FPlatformMisc::RequestExit(false);
			return;
		}

		const FVfxShowcaseSpec& Spec = Specs[SpecIdx];
		if (VfxShotStageFrames == 1)
		{
			Mgr->ResetEffects();
			constexpr int32 SimSteps = 34;
			const float StepDt = Spec.DurationS / float(SimSteps);
			for (int32 S = 0; S <= SimSteps; ++S)
			{
				const float Alpha = float(S) / float(SimSteps);
				const float BackDistCm = Spec.PathLenCm * (1.f - Alpha);
				const float LatOffsetCm = Spec.ArcLatCm * FMath::Square(1.f - Alpha);
				const FVector StepOffset = -CarFwd * BackDistCm + CarRight * LatOffsetCm;

				TourSlip::FWheelSlipVfxAudioState SynthWheels[4];
				for (int32 C = 0; C < 4; ++C)
				{
					TourSlip::FWheelSlipVfxAudioState& W = SynthWheels[C];
					W.ContactPointCm = FVector3f(BaseContacts[C] + StepOffset);
					W.ContactNormal = FVector3f(BaseNormals[C]);
					W.WheelLongAxis = FVector3f(CarFwd);
					W.WheelVelWorldMps = FVector3f(CarFwd * Spec.RoadSpeedMps);
					W.RoadSpeedMps = Spec.RoadSpeedMps;
					W.WheelRadiusM = 0.340f;
					W.TireWidthM = TireWidths[C];
					W.FzN = 3600.f;
					W.SurfaceKind = TourSlip::ESurfaceKind::DryAsphalt;
					W.bSupported = 1;
					W.bDrivenWheel = (C >= 2) ? 1u : 0u;
					const bool bActiveCorner = (!Spec.bRearOnly || C >= 2);
					if (bActiveCorner)
					{
						W.DriftIntensity = Spec.DriftI;
						W.LockupIntensity = Spec.LockupI;
						W.BurnoutIntensity = Spec.BurnoutI;
						W.SlipPowerW = Spec.SlipPowerW;
						W.VSlipTotalMps = Spec.VSlipTotalMps;
						W.VSlipLonMps = (Spec.BurnoutI > 0.f) ? Spec.VSlipTotalMps : (Spec.bLocked ? -Spec.VSlipTotalMps : 0.f);
						W.VSlipLatMps = (Spec.DriftI > 0.f) ? Spec.VSlipTotalMps : 0.f;
						W.SlipAngleRad = (Spec.DriftI > 0.f) ? (0.14f + 0.16f * Spec.DriftI) : 0.f;
						W.T_flash = Spec.TFlashC;
						W.T_bulk = 92.f;
						W.bLocked = Spec.bLocked;
						W.bWheelSpinning = (Spec.BurnoutI > 0.f) ? 1u : 0u;
					}
				}
				Mgr->StepCar(9001u, SynthWheels, true, 480.f, StepDt);
				Mgr->CommitFrame(CamPos, CamRot, StepDt);
			}
			// Final zero-dt commit locks exact showcase geometry while TSR converges across upcoming frames.
			Mgr->CommitFrame(CamPos, CamRot, 0.f);
		}
		else
		{
			Mgr->CommitFrame(CamPos, CamRot, 0.f);
		}

		if (VfxShotStageFrames == 8)
		{
			const FString ShotPath = VfxShotOutDir / Spec.FileName;
			FScreenshotRequest::RequestScreenshot(ShotPath, false, false);
			const FLinearColor LastRgb = Mgr->GetSmokePool().GetLastSpawnedRubberBaseRgb();
			UE_LOG(LogTemp, Display,
				TEXT("TOUR TIREVFX SHOT [%s] path=%s skidQuads=%llu skidMaxAlpha=%.3f activePuffs=%d rubberSpawned=%llu maxSmokePeakAlpha=%.3f maxSmokeEndRadiusCm=%.1f smokeRgb=(%.2f,%.2f,%.2f) drawCalls=%d"),
				Spec.Label, *ShotPath,
				static_cast<unsigned long long>(Mgr->GetTotalSkidQuadsEmitted()),
				Mgr->GetSkidmarkPool().GetMaxActiveQuadAlpha(),
				Mgr->GetActivePuffCount(),
				static_cast<unsigned long long>(Mgr->GetSmokePool().GetTotalPuffsSpawnedByKind(TourTireEffects::EPuffKind::RubberSmoke)),
				Mgr->GetSmokePool().GetMaxActiveRubberPeakAlpha(),
				Mgr->GetSmokePool().GetMaxActiveRubberEndRadiusCm(),
				LastRgb.R, LastRgb.G, LastRgb.B,
				Mgr->GetTotalDrawCallCount());
		}
		else if (VfxShotStageFrames >= 16)
		{
			++VfxShotStage;
			VfxShotStageFrames = 0;
		}
		return;
	}
#endif

	const FVector3f LiveWindMps = WxSub ? WxSub->GetVisualState().WindVelocityMps : FVector3f::ZeroVector;
	const FLinearColor LiveSkyTint = WxSub ? WxSub->GetVisualState().SunAndSkyTint : FLinearColor(0.45f, 0.52f, 0.62f, 1.0f);
	if (!WetCarCandidates.IsEmpty())
	{
		WetCarCandidates.Sort([](const FCandidateSprayCar& A, const FCandidateSprayCar& B) { return A.SortKey < B.SortKey; });
		const int32 NumUse = FMath::Min(WetCarCandidates.Num(), TourTireEffects::Constants::MaxSprayRearLampCars);
		TArray<TourTireEffects::FWetSprayRearLampSample, TInlineAllocator<TourTireEffects::Constants::MaxSprayRearLampCars>> LampList;
		TArray<TourTireEffects::FWetSprayGpuCarSample, TInlineAllocator<TourTireEffects::Constants::MaxSprayRearLampCars>> GpuList;
		for (int32 K = 0; K < NumUse; ++K)
		{
			LampList.Add(WetCarCandidates[K].Lamp);
			if (WetCarCandidates[K].Gpu.SpeedCmS >= 700.0f)
			{
				GpuList.Add(WetCarCandidates[K].Gpu);
			}
		}
		Mgr->PushWetSprayRearLamps(LampList);
		Mgr->UpdateGpuSprayDroplets(CamPos, CamFovDeg, LiveWindMps, LiveSkyTint, GpuList, !bRenderStabilityFrozen && !GpuList.IsEmpty(), CamForward);
	}
	else
	{
		Mgr->PushWetSprayRearLamps({});
		Mgr->UpdateGpuSprayDroplets(CamPos, CamFovDeg, LiveWindMps, LiveSkyTint, {}, false, CamForward);
	}
	Mgr->CommitFrame(CamPos, CamRot, DeltaTime, LiveWindMps);
}
