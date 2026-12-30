#pragma once

#include "CoreMinimal.h"
#include "Components/MeshComponent.h"
#include "TourVfxQuadMeshComponent.generated.h"

namespace TourVfxQuadMeshConstants
{
	// Dynamic VFX shaders (skidmarks, smoke plumes, wet tire spray, exhaust backfire) consume only
	// UV0 + UV1; dropping ProcMesh's unused UV2/UV3 halves per-frame TexCoord vertex-buffer upload.
	inline constexpr uint32 NumTexCoords          = 2;
	inline constexpr int32 VerticesPerTriangle    = 3;
	inline constexpr int32 VerticesPerQuad        = 4;     // vertices per dynamic VFX billboard/ribbon quad
	inline constexpr int32 IndicesPerQuad         = 6;     // indices per dynamic VFX quad (2 triangles)
	inline constexpr int32 TrianglesPerQuad       = 2;     // triangles per dynamic VFX quad
	inline constexpr float NormalUnitToleranceSq  = 1.e-6f;
	inline constexpr float TangentFallbackZThresh = 0.99f;
	inline constexpr float CollapsedQuadTolSqCm2  = 1.e-6f; // cm^2, threshold classifying a 4-vertex quad as collapsed/inactive
	inline constexpr int8 TangentBasisSignPos     = 127;
	inline constexpr uint8 DefaultWhiteChannel    = 255;
	inline constexpr bool DefaultUnlitCompactVertexUpdate = true; // P1.2-B1: default true for Unlit dynamic VFX quad meshes
	// Wave 2.2B (B1): Local-bounds hysteresis padding so moving VFX packs do not dirty RenderTransform every frame.
	inline constexpr double BoundsHysteresisPadXYCm = 2500.0; // cm (25 m) XY padding on dynamic bounds growth
	inline constexpr double BoundsHysteresisPadZCm  = 600.0;  // cm (6 m) Z padding on dynamic bounds growth
}

/** Diagnostic counters for P1.2-B1 / Wave 2.2B Unlit compact vertex update verification. */
struct FTourVfxQuadUpdateStats
{
	uint64 TotalUpdateCount = 0;
	uint64 TangentBufferLockCount = 0;
	uint64 PositionBufferLockCount = 0;
	uint64 TexCoordBufferLockCount = 0;
	uint64 TransformDirtyCount = 0;
	uint64 PooledUploadReuseCount = 0;
	int32 LastUploadedVertexCount = 0;
	int32 LastActiveQuadCount = 0;
	int32 LastTotalVertexCount = 0;
};

/** Compact dynamic VFX vertex (44 bytes vs 148 bytes for FProcMeshVertex). */
struct FTourVfxQuadVertex
{
	FVector3f Position = FVector3f::ZeroVector;
	FVector3f Normal   = FVector3f::UpVector;
	FVector2f UV0      = FVector2f::ZeroVector;
	FVector2f UV1      = FVector2f::ZeroVector;
	FColor Color       = FColor::White;
};

/** Single dynamic VFX mesh section stored on Game Thread for proxy creation & in-place updates. */
struct FTourVfxQuadSection
{
	TArray<FTourVfxQuadVertex> Vertices;
	TArray<uint32> Indices;
	FBox SectionLocalBox = FBox(ForceInit);
	int32 ActiveQuadCount = INDEX_NONE; // INDEX_NONE = draw full section index buffer; >= 0 = prefix active quads
	bool bSectionVisible = true;

	void Reset()
	{
		Vertices.Reset();
		Indices.Reset();
		SectionLocalBox.Init();
		ActiveQuadCount = INDEX_NONE;
		bSectionVisible = true;
	}
};

/**
 * Performance 1.1 (P1.1-A): Lightweight, zero-ray-tracing dynamic VFX quad mesh component.
 *
 * Replaces UProceduralMeshComponent on per-frame dynamic unlit VFX (tire skidmarks, smoke/dust
 * plumes, wet tire spray, and exhaust backfire flames). Unlike UE 5.9 FProceduralMeshSceneProxy,
 * whose UpdateSection_RenderThread unconditionally releases & rebuilds DX12 HWRT BLAS whenever
 * IsRayTracingEnabled() is true (ignoring bVisibleInRayTracing = false), this component's scene
 * proxy explicitly overrides IsRayTracingRelevant() == false and HasRayTracingRepresentation() ==
 * false, never allocates FRayTracingGeometry, and uploads compact 2-UV vertex buffers in place.
 */
UCLASS(NotBlueprintable, Transient)
class UNREALTOUR_API UTourVfxQuadMeshComponent : public UMeshComponent
{
	GENERATED_BODY()

public:
	UTourVfxQuadMeshComponent(const FObjectInitializer& ObjectInitializer = FObjectInitializer::Get());

	void CreateMeshSection_LinearColor(
		int32 SectionIndex,
		const TArray<FVector>& Vertices,
		const TArray<int32>& Triangles,
		const TArray<FVector>& Normals,
		const TArray<FVector2D>& UV0,
		const TArray<FVector2D>& UV1,
		const TArray<FLinearColor>& VertexColors,
		bool bSRGBConversion = false,
		int32 ActiveQuadCount = INDEX_NONE);

	void UpdateMeshSection_LinearColor(
		int32 SectionIndex,
		const TArray<FVector>& Vertices,
		const TArray<FVector>& Normals,
		const TArray<FVector2D>& UV0,
		const TArray<FVector2D>& UV1,
		const TArray<FLinearColor>& VertexColors,
		bool bSRGBConversion = true,
		int32 ActiveQuadCount = INDEX_NONE);

	void ClearMeshSection(int32 SectionIndex);
	void ClearAllMeshSections();
	void SetMeshSectionVisible(int32 SectionIndex, bool bNewVisibility);
	bool IsMeshSectionVisible(int32 SectionIndex) const;
	int32 GetNumSections() const { return Sections.Num(); }

	// P1.2-B1: Named config for Unlit dynamic VFX quad meshes (default true).
	// Skips per-frame ComputeOrthonormalBasis() & TangentsVertexBuffer uploads and locks/draws
	// only ActiveQuadCount * VerticesPerQuad active prefix vertices.
	bool bUnlitCompactVertexUpdate = TourVfxQuadMeshConstants::DefaultUnlitCompactVertexUpdate;
	void SetUnlitCompactVertexUpdate(bool bEnable) { bUnlitCompactVertexUpdate = bEnable; }
	bool IsUnlitCompactVertexUpdate() const { return bUnlitCompactVertexUpdate; }
	const FTourVfxQuadUpdateStats& GetLastUpdateStats() const { return UpdateStats; }
	void ResetUpdateStats() { UpdateStats = FTourVfxQuadUpdateStats{}; }

	// Pure helper to resolve the active prefix quad count (explicit caller hint or automatic
	// trailing-collapsed-quad trim) for unit tests and compact uploads.
	static int32 ResolveActiveQuadCount(
		const TArray<FVector>& Vertices,
		int32 RequestedActiveQuadCount);

	// P1.1-A invariant: dynamic unlit VFX quad meshes are strictly non-RT-relevant (zero BLAS).
	static constexpr bool bSceneProxyRayTracingRelevant = false;
	bool IsRayTracingRelevant() const { return bSceneProxyRayTracingRelevant; }

	//~ Begin UPrimitiveComponent Interface
	virtual FPrimitiveSceneProxy* CreateSceneProxy() override;
	//~ End UPrimitiveComponent Interface

	//~ Begin UMeshComponent Interface
	virtual int32 GetNumMaterials() const override;
	//~ End UMeshComponent Interface

	//~ Begin USceneComponent Interface
	virtual FBoxSphereBounds CalcBounds(const FTransform& LocalToWorld) const override;
	//~ End USceneComponent Interface

private:
	friend class FTourVfxQuadMeshSceneProxy;

	void UpdateLocalBounds(bool bForceTransformDirty = false);

	TArray<FTourVfxQuadSection> Sections;
	FBoxSphereBounds LocalBounds = FBoxSphereBounds(FVector::ZeroVector, FVector::ZeroVector, 0.0f);
	FBox RegisteredLocalBox = FBox(ForceInit);
	bool bHasRegisteredBounds = false;
	TSharedPtr<struct FTourVfxQuadUploadPool, ESPMode::ThreadSafe> UploadPool;
	FTourVfxQuadUpdateStats UpdateStats;
};
