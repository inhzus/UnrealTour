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
	inline constexpr float NormalUnitToleranceSq  = 1.e-6f;
	inline constexpr float TangentFallbackZThresh = 0.99f;
	inline constexpr int8 TangentBasisSignPos     = 127;
	inline constexpr uint8 DefaultWhiteChannel    = 255;
}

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
	bool bSectionVisible = true;

	void Reset()
	{
		Vertices.Reset();
		Indices.Reset();
		SectionLocalBox.Init();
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
		bool bSRGBConversion = false);

	void UpdateMeshSection_LinearColor(
		int32 SectionIndex,
		const TArray<FVector>& Vertices,
		const TArray<FVector>& Normals,
		const TArray<FVector2D>& UV0,
		const TArray<FVector2D>& UV1,
		const TArray<FLinearColor>& VertexColors,
		bool bSRGBConversion = true);

	void ClearMeshSection(int32 SectionIndex);
	void ClearAllMeshSections();
	void SetMeshSectionVisible(int32 SectionIndex, bool bNewVisibility);
	bool IsMeshSectionVisible(int32 SectionIndex) const;
	int32 GetNumSections() const { return Sections.Num(); }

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

	void UpdateLocalBounds();

	TArray<FTourVfxQuadSection> Sections;
	FBoxSphereBounds LocalBounds = FBoxSphereBounds(FVector::ZeroVector, FVector::ZeroVector, 0.0f);
};
