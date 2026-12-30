#pragma once

#include "CoreMinimal.h"
#include "CircuitMesh.h"
#include "TourCircuitSurvey.h"
#include "Templates/Function.h"

class ATourTrack;
class UProceduralMeshComponent;
class UStaticMeshComponent;
class UTexture2D;

namespace TourCircuit
{
// Shared Nanite asset load summary populated from Content/<Circuit>/VenueNanite.manifest.
struct FCircuitNaniteLoadResult
{
	bool bLoadedGuardrails = false;
	bool bLoadedTyreWalls = false;
	bool bLoadedStructures = false;
	bool bLoadedTerrain = false;
	bool bLoadedNearTerrain = false;
	int32 GuardrailTileCount = 0;
	int32 TyreWallTileCount = 0;
	int32 StructureTileCount = 0;
	int32 TerrainTileCount = 0;
	int32 NearTerrainTileCount = 0;
	int32 NearTerrainTriCount = 0;
	TArray<UStaticMeshComponent*> GuardrailComponents;
	TArray<UStaticMeshComponent*> TyreWallComponents;
	TArray<UStaticMeshComponent*> StructureComponents;
	TArray<UStaticMeshComponent*> TerrainComponents;
	TArray<UStaticMeshComponent*> NearTerrainComponents;
};

// Shared 0.75 m occupancy and 3-4 Euclidean Chamfer distance-field mask used across
// surveyed 3D circuits (Spa, Suzuka, Monza) to drive 2048x2048 Height-Lerp ground shaders.
struct UNREALTOUR_API FCircuitGroundMask
{
	static constexpr double CellCm = 75.0;
	static constexpr double DistUnitM = CellCm * 0.01 / 3.0; // 0.25 m per Chamfer third

	static constexpr uint8 FlagPaved = 1u << 0;     // Paved asphalt runoff & pit lanes
	static constexpr uint8 FlagGravel = 1u << 1;    // FIA raked gravel traps
	static constexpr uint8 FlagStructure = 1u << 2; // Guardrails, tyre walls & ground structures
	static constexpr uint8 FlagRoad = 1u << 3;      // Racing tarmac, kerbs & astroturf apron

	double MinX = 0.0;
	double MinY = 0.0;
	double MaxX = 0.0;
	double MaxY = 0.0;
	int32 NX = 0;
	int32 NY = 0;
	TArray<uint8> Flags;
	TArray<uint8> DistBorder;   // 3-4 Chamfer distance to road/runoff/gravel edge
	TArray<uint8> DistBarrier;  // 3-4 Chamfer distance to barriers/structures
	TArray<uint8> DistGravel;   // 3-4 Chamfer distance to gravel traps
	TArray<uint8> DistGrass;    // 3-4 Chamfer distance inward from grass
	bool bBuilt = false;

	void Initialize(const FBox& SurveyBoundsCm);
	void MarkTriangle(const FVector& A, const FVector& B, const FVector& C, uint8 Flag);
	void MarkBatch(const FBatch& Batch, uint8 Flag, const FBox2D* SkipHighAabbCm = nullptr, double SkipMinZCm = 1e18);
	void Finalize();

	uint8 SampleFlags(double X, double Y) const;
	float BorderDistM(double X, double Y) const;
	float BarrierDistM(double X, double Y) const;
	float GravelDistM(double X, double Y) const;

	// Pack R=DistBorder/16m, G=DistBarrier/10m, B=DistGravel/12m, A=DistGrass/32m into 2048x2048 BGRA8.
	void BuildDistanceTexturePixels(TArray<FColor>& OutPixels) const;
	UTexture2D* CreateDistanceTextureNamed(UObject* Outer, const TCHAR* TextureName, const TCHAR* LogCircuitName) const;
	FLinearColor DistanceTextureBounds() const;
};

// Wrapped smoothstep envelope across a closed-loop track of length LengthCm.
UNREALTOUR_API double CircuitEnvelopeWrap(double D, double LengthCm, double Start, double End, double Blend);

// Load an STFB v1 binary elevation fallback grid from disk.
UNREALTOUR_API bool LoadCircuitTerrainFallbackBin(const FString& Path, FElevationFallbackGrid& OutGrid);

// Evaluate exact 3D road surface Z (cm) including FIA camber and fading parabolic drainage crown.
UNREALTOUR_API double EvalSurveyRoadSurfaceZCm(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm);

// Evaluate 3D road surface point at row, signed lateral offset (cm), and extra height along RoadUp (cm).
UNREALTOUR_API FVector EvalSurveyRoadOffsetSurface(const FTourCircuitSurvey& Survey, int32 Row,
                                                   double LateralCm, double ExtraUpCm = 0.0);

// Append a textured quad with explicit UV bounds to an FBatch.
UNREALTOUR_API void AppendCircuitQuadWithUV(FBatch& Batch, const FVector& P0, const FVector& P1,
                                            const FVector& P2, const FVector& P3,
                                            const FLinearColor& Col,
                                            double U0, double U1, double V0, double V1);

// Append a closed or open solid barrier/wall strip with per-segment face colors.
UNREALTOUR_API void AppendCircuitWallStrip(
	FBatch& Batch,
	const TArray<FVector>& InnerBot,
	const TArray<FVector>& InnerTop,
	const TArray<FVector>& OuterTop,
	const TArray<FVector>& OuterBot,
	TArrayView<const FLinearColor> FaceColors,
	const FLinearColor& TopColor,
	bool bClosedLoop,
	bool bAlternateStripes,
	const FLinearColor& StripeColorA,
	const FLinearColor& StripeColorB,
	float BackShade = 0.76f,
	float BottomShade = 0.55f);

// Overload for uniform-color wall strips (e.g., Spa Armco/tyre walls).
UNREALTOUR_API void AppendCircuitWallStripUniform(
	FBatch& Batch,
	const TArray<FVector>& InnerBot,
	const TArray<FVector>& InnerTop,
	const TArray<FVector>& OuterTop,
	const TArray<FVector>& OuterBot,
	const FLinearColor& FaceColor,
	const FLinearColor& TopColor,
	bool bClosedLoop,
	bool bAlternateStripes,
	const FLinearColor& StripeColorA,
	const FLinearColor& StripeColorB,
	float BackShade = 0.72f,
	float BottomShade = 0.50f);

// Build watertight FarTerrain (omitting near-corridor cells) + linear-Z-stitched NearTerrain
// with optional interior 3x3 binomial smoothing passes.
UNREALTOUR_API void BuildWatertightVisualTerrain(
	const FElevationFallbackGrid& Grid,
	const TArray<uint8>& NearCellTier,
	int32 MinCx,
	int32 MaxCx,
	int32 MinCy,
	int32 MaxCy,
	int32 NearSubdiv,
	int32 BinomialSmoothPasses,
	double MaxColorDistM,
	TFunctionRef<double(double X, double Y, double* OutAbsDistCm, double* OutClearWallM)> EvalZFn,
	TFunctionRef<bool(double X, double Y, double AbsDistCm, double ClearWallM)> SmoothMaskFn,
	TFunctionRef<FColor(double ZCm, double DistM)> ColorFn,
	FBatch& OutFarTerrain,
	FBatch& OutNearTerrain);

// Build two-tier Chaos off-track terrain collision (CoarseStep grid far + HighResSubdiv cells where NearCellTier==2).
UNREALTOUR_API void BuildTwoTierTerrainCollision(
	const FElevationFallbackGrid& Grid,
	const TArray<uint8>& NearCellTier,
	int32 CoarseStep,
	int32 HighResSubdiv,
	int32 HighResReserveHint,
	TFunctionRef<double(double X, double Y)> EvalZFn,
	FBatch& OutTerrainCollision);

// Load offline-cooked Nanite StaticMeshes listed in Content/<ManifestRelDir>/VenueNanite.manifest.
bool LoadCircuitNaniteAssets(
	ATourTrack& Track,
	UProceduralMeshComponent* VisualRoot,
	UProceduralMeshComponent* TerrainRoot,
	const TCHAR* ManifestRelDir,
	const TCHAR* AssetPackageRoot,
	const TCHAR* LogCircuitName,
	FCircuitNaniteLoadResult& OutResult);

// Track 3.0 Wave 0 SSOT: Unified asphalt-to-gravel split evaluator shared by Builder,
// Scenery (ContinuousGravelLips), and Weathering (FIA runoff chevrons) so lips and paint
// stripes never drift out of sync with the generated gravel trap boundary.
UNREALTOUR_API bool EvalSpaGravelSplitCm(
	double HalfWidthCm,
	double WallDistCm,
	bool bZoneHasGravel,
	double& OutInnerEdgeCm,
	double& OutGravelEdgeCm,
	double& OutWallSpanCm);

UNREALTOUR_API bool EvalMonzaGravelSplitCm(
	double HalfWidthCm,
	double WallDistCm,
	bool bDeepGravel,
	double MinPavedMarginCm,
	double& OutInnerEdgeCm,
	double& OutGravelEdgeCm,
	double& OutWallSpanCm);

// Track 3.0 Wave 0 SSOT: Analytical skew-projection bounds [OutMinM, OutMaxM] along an
// underpass centerline at signed LateralCm that remain strictly beneath an overhead bridge soffit.
UNREALTOUR_API void EvalCrossoverSoffitSpanM(
	double UnderpassCenterM,
	double CrossingAngleDeg,
	double OverpassSoffitHalfWidthCm,
	double UnderpassLateralCm,
	double EndMarginCm,
	double& OutMinM,
	double& OutMaxM);

// Track 3.0 Wave 0 SSOT: Shared weathering decal quad & spline strip emitters.
UNREALTOUR_API void AppendCircuitWeatheringQuad(
	FBatch& Batch,
	const FVector& P0,
	const FVector& P1,
	const FVector& P2,
	const FVector& P3,
	double U0,
	double U1,
	double V0,
	double V1,
	double TypeId,
	double Param,
	const FLinearColor& Tint,
	float Alpha);

// Track 3.1 Wave 1: Pure-visual NoCollision outer horizon terrain skirt stitched watertight
// to TerrainFallback.bin perimeter (+/-4.5 km), eliminating rectangular aerial cutoff edges
// without touching TerrainFallback.bin or Chaos TerrainCollision.
struct FHorizonTerrainSkirtConfig
{
	double OuterHalfExtentCm = 450000.0; // +/-4.5 km horizon coverage
	int32  RadialRings       = 10;       // Geometrically expanding outward rings
	double RidgeAmpCm        = 3200.0;   // Low-frequency outer horizon hill undulation (cm)
	double EastSlopeCm       = 0.0;      // Directional outer elevation bias at +X edge (cm)
	double WestSlopeCm       = 0.0;      // Directional outer elevation bias at -X edge (cm)
	double NorthSlopeCm      = 0.0;      // Directional outer elevation bias at +Y edge (cm)
	double SouthSlopeCm      = 0.0;      // Directional outer elevation bias at -Y edge (cm)
	FLinearColor OuterColor  = FLinearColor(0.025f, 0.060f, 0.024f, 1.0f);
};

UNREALTOUR_API void BuildHorizonTerrainSkirt(
	const FElevationFallbackGrid& Grid,
	const FHorizonTerrainSkirtConfig& Config,
	FBatch& OutSkirt);

// Track 3.1 Wave 1: Feathered 42-55 cm vertex-alpha verge transition skirt (M_VergeSkirt)
// along surveyed circuit runoff/gravel/road edges meeting grass (pure visual, NoCollision).
UNREALTOUR_API void BuildBatchEdgeTransitionSkirts(
	const FBatch& SourceBatch,
	bool bIsGravel,
	const FCircuitGroundMask& Mask,
	TFunctionRef<double(double X, double Y)> EvalTerrainZCm,
	FBatch& OutSkirt);
} // namespace TourCircuit
