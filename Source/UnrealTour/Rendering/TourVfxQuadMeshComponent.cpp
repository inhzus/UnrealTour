#include "TourVfxQuadMeshComponent.h"

#include "DynamicMeshBuilder.h"
#include "Engine/Engine.h"
#include "MaterialDomain.h"
#include "Materials/Material.h"
#include "Materials/MaterialRenderProxy.h"
#include "PrimitiveDrawingUtils.h"
#include "PrimitiveSceneProxy.h"
#include "PrimitiveUniformShaderParametersBuilder.h"
#include "PrimitiveViewRelevance.h"
#include "RenderUtils.h"
#include "SceneInterface.h"
#include "SceneView.h"
#include "StaticMeshResources.h"

namespace TourVfxQuadMeshInternal
{
	using namespace TourVfxQuadMeshConstants;

	FORCEINLINE void ComputeOrthonormalBasis(const FVector3f& InNormal, FVector3f& OutTangentX, FVector3f& OutTangentY, FVector3f& OutTangentZ)
	{
		OutTangentZ = (InNormal.SizeSquared() > NormalUnitToleranceSq)
			? InNormal.GetUnsafeNormal()
			: FVector3f::UpVector;
		const FVector3f RefAxis = (FMath::Abs(OutTangentZ.Z) < TangentFallbackZThresh)
			? FVector3f::UpVector
			: FVector3f::ForwardVector;
		OutTangentX = FVector3f::CrossProduct(RefAxis, OutTangentZ).GetSafeNormal();
		OutTangentY = FVector3f::CrossProduct(OutTangentZ, OutTangentX);
	}

	FORCEINLINE void FillDynamicVertex(FDynamicMeshVertex& OutVert, const FTourVfxQuadVertex& Src)
	{
		FVector3f TangentX, TangentY, TangentZ;
		ComputeOrthonormalBasis(Src.Normal, TangentX, TangentY, TangentZ);

		OutVert.Position = Src.Position;
		OutVert.Color = Src.Color;
		OutVert.TextureCoordinate[0] = Src.UV0;
		OutVert.TextureCoordinate[1] = Src.UV1;
		OutVert.TangentX = TangentX;
		OutVert.TangentZ = TangentZ;
		OutVert.TangentZ.Vector.W = TangentBasisSignPos;
	}
}

class FTourVfxQuadProxySection
{
public:
	UMaterialInterface* Material = nullptr;
	FStaticMeshVertexBuffers VertexBuffers;
	FDynamicMeshIndexBuffer32 IndexBuffer;
	FLocalVertexFactory VertexFactory;
	bool bSectionVisible = true;

	explicit FTourVfxQuadProxySection(ERHIFeatureLevel::Type InFeatureLevel)
		: VertexFactory(InFeatureLevel, "FTourVfxQuadProxySection")
	{
	}
};

struct FTourVfxQuadSectionUpdateData
{
	int32 TargetSection = 0;
	TArray<FTourVfxQuadVertex> NewVertexBuffer;
};

class FTourVfxQuadMeshSceneProxy final : public FPrimitiveSceneProxy
{
public:
	virtual SIZE_T GetTypeHash() const override
	{
		static size_t UniquePointer;
		return reinterpret_cast<size_t>(&UniquePointer);
	}

	explicit FTourVfxQuadMeshSceneProxy(UTourVfxQuadMeshComponent* Component)
		: FPrimitiveSceneProxy(Component)
		, MaterialRelevance(Component->GetMaterialRelevance(GetScene().GetShaderPlatform()))
	{
		const int32 NumSections = Component->Sections.Num();
		Sections.AddZeroed(NumSections);

		for (int32 SectionIdx = 0; SectionIdx < NumSections; ++SectionIdx)
		{
			const FTourVfxQuadSection& SrcSection = Component->Sections[SectionIdx];
			if (SrcSection.Indices.Num() <= 0 || SrcSection.Vertices.Num() <= 0)
			{
				continue;
			}

			FTourVfxQuadProxySection* NewSection = new FTourVfxQuadProxySection(GetScene().GetFeatureLevel());

			const int32 NumVerts = SrcSection.Vertices.Num();
			TArray<FDynamicMeshVertex> DynVerts;
			DynVerts.SetNumUninitialized(NumVerts);
			for (int32 VertIdx = 0; VertIdx < NumVerts; ++VertIdx)
			{
				TourVfxQuadMeshInternal::FillDynamicVertex(DynVerts[VertIdx], SrcSection.Vertices[VertIdx]);
			}

			NewSection->IndexBuffer.Indices = SrcSection.Indices;
			NewSection->VertexBuffers.InitFromDynamicVertex(
				&NewSection->VertexFactory,
				DynVerts,
				TourVfxQuadMeshConstants::NumTexCoords);

			BeginInitResource(&NewSection->VertexBuffers.PositionVertexBuffer);
			BeginInitResource(&NewSection->VertexBuffers.StaticMeshVertexBuffer);
			BeginInitResource(&NewSection->VertexBuffers.ColorVertexBuffer);
			BeginInitResource(&NewSection->IndexBuffer);
			BeginInitResource(&NewSection->VertexFactory);

			NewSection->Material = Component->GetMaterial(SectionIdx);
			if (NewSection->Material == nullptr)
			{
				NewSection->Material = UMaterial::GetDefaultMaterial(MD_Surface);
			}
			NewSection->bSectionVisible = SrcSection.bSectionVisible;
			Sections[SectionIdx] = NewSection;
		}
	}

	virtual ~FTourVfxQuadMeshSceneProxy() override
	{
		for (FTourVfxQuadProxySection* Section : Sections)
		{
			if (Section != nullptr)
			{
				Section->VertexBuffers.PositionVertexBuffer.ReleaseResource();
				Section->VertexBuffers.StaticMeshVertexBuffer.ReleaseResource();
				Section->VertexBuffers.ColorVertexBuffer.ReleaseResource();
				Section->IndexBuffer.ReleaseResource();
				Section->VertexFactory.ReleaseResource();
				delete Section;
			}
		}
	}

	void UpdateSection_RenderThread(FRHICommandListBase& RHICmdList, FTourVfxQuadSectionUpdateData* SectionData)
	{
		if (SectionData == nullptr)
		{
			return;
		}

		if (Sections.IsValidIndex(SectionData->TargetSection) && Sections[SectionData->TargetSection] != nullptr)
		{
			FTourVfxQuadProxySection* Section = Sections[SectionData->TargetSection];
			const int32 NumVerts = SectionData->NewVertexBuffer.Num();
			if (NumVerts == static_cast<int32>(Section->VertexBuffers.PositionVertexBuffer.GetNumVertices()))
			{
				for (int32 VertIdx = 0; VertIdx < NumVerts; ++VertIdx)
				{
					const FTourVfxQuadVertex& Src = SectionData->NewVertexBuffer[VertIdx];
					FVector3f TangentX, TangentY, TangentZ;
					TourVfxQuadMeshInternal::ComputeOrthonormalBasis(Src.Normal, TangentX, TangentY, TangentZ);

					Section->VertexBuffers.PositionVertexBuffer.VertexPosition(VertIdx) = Src.Position;
					Section->VertexBuffers.StaticMeshVertexBuffer.SetVertexTangents(VertIdx, TangentX, TangentY, TangentZ);
					Section->VertexBuffers.StaticMeshVertexBuffer.SetVertexUV(VertIdx, 0, Src.UV0);
					Section->VertexBuffers.StaticMeshVertexBuffer.SetVertexUV(VertIdx, 1, Src.UV1);
					Section->VertexBuffers.ColorVertexBuffer.VertexColor(VertIdx) = Src.Color;
				}

				{
					auto& VB = Section->VertexBuffers.PositionVertexBuffer;
					const uint32 SizeBytes = VB.GetNumVertices() * VB.GetStride();
					void* Data = RHICmdList.LockBuffer(VB.VertexBufferRHI, 0, SizeBytes, RLM_WriteOnly);
					FMemory::Memcpy(Data, VB.GetVertexData(), SizeBytes);
					RHICmdList.UnlockBuffer(VB.VertexBufferRHI);
				}

				{
					auto& VB = Section->VertexBuffers.ColorVertexBuffer;
					const uint32 SizeBytes = VB.GetNumVertices() * VB.GetStride();
					void* Data = RHICmdList.LockBuffer(VB.VertexBufferRHI, 0, SizeBytes, RLM_WriteOnly);
					FMemory::Memcpy(Data, VB.GetVertexData(), SizeBytes);
					RHICmdList.UnlockBuffer(VB.VertexBufferRHI);
				}

				{
					auto& VB = Section->VertexBuffers.StaticMeshVertexBuffer;
					const uint32 TangentBytes = VB.GetTangentSize();
					void* TangentData = RHICmdList.LockBuffer(VB.TangentsVertexBuffer.VertexBufferRHI, 0, TangentBytes, RLM_WriteOnly);
					FMemory::Memcpy(TangentData, VB.GetTangentData(), TangentBytes);
					RHICmdList.UnlockBuffer(VB.TangentsVertexBuffer.VertexBufferRHI);

					const uint32 TexCoordBytes = VB.GetTexCoordSize();
					void* TexCoordData = RHICmdList.LockBuffer(VB.TexCoordVertexBuffer.VertexBufferRHI, 0, TexCoordBytes, RLM_WriteOnly);
					FMemory::Memcpy(TexCoordData, VB.GetTexCoordData(), TexCoordBytes);
					RHICmdList.UnlockBuffer(VB.TexCoordVertexBuffer.VertexBufferRHI);
				}
			}
		}

		delete SectionData;
	}

	void SetSectionVisibility_RenderThread(int32 SectionIndex, bool bNewVisibility)
	{
		check(IsInRenderingThread());
		if (Sections.IsValidIndex(SectionIndex) && Sections[SectionIndex] != nullptr)
		{
			Sections[SectionIndex]->bSectionVisible = bNewVisibility;
		}
	}

	virtual void GetDynamicMeshElements(
		const TArray<const FSceneView*>& Views,
		const FSceneViewFamily& ViewFamily,
		uint32 VisibilityMap,
		FMeshElementCollector& Collector) const override
	{
		const bool bWireframe = AllowDebugViewmodes() && ViewFamily.EngineShowFlags.Wireframe;
		FColoredMaterialRenderProxy* WireframeMaterialInstance = nullptr;
		if (bWireframe)
		{
			WireframeMaterialInstance = new FColoredMaterialRenderProxy(
				GEngine->WireframeMaterial ? GEngine->WireframeMaterial->GetRenderProxy() : nullptr,
				FLinearColor(0.0f, 0.5f, 1.0f));
			Collector.RegisterOneFrameMaterialProxy(WireframeMaterialInstance);
		}

		for (const FTourVfxQuadProxySection* Section : Sections)
		{
			if (Section == nullptr || !Section->bSectionVisible || Section->IndexBuffer.Indices.Num() < TourVfxQuadMeshConstants::VerticesPerTriangle)
			{
				continue;
			}

			FMaterialRenderProxy* MaterialProxy = bWireframe
				? static_cast<FMaterialRenderProxy*>(WireframeMaterialInstance)
				: Section->Material->GetRenderProxy();

			for (int32 ViewIndex = 0; ViewIndex < Views.Num(); ++ViewIndex)
			{
				if ((VisibilityMap & (1u << ViewIndex)) == 0)
				{
					continue;
				}

				FMeshBatch& Mesh = Collector.AllocateMesh();
				FMeshBatchElement& BatchElement = Mesh.Elements[0];
				BatchElement.IndexBuffer = &Section->IndexBuffer;
				Mesh.bWireframe = bWireframe;
				Mesh.VertexFactory = &Section->VertexFactory;
				Mesh.MaterialRenderProxy = MaterialProxy;

				FDynamicPrimitiveUniformBuffer& DynamicPrimitiveUniformBuffer = Collector.AllocateOneFrameResource<FDynamicPrimitiveUniformBuffer>();
				FPrimitiveUniformShaderParametersBuilder Builder;
				BuildUniformShaderParameters(Builder);
				DynamicPrimitiveUniformBuffer.Set(Collector.GetRHICommandList(), Builder);
				BatchElement.PrimitiveUniformBufferResource = &DynamicPrimitiveUniformBuffer.UniformBuffer;

				BatchElement.FirstIndex = 0;
				BatchElement.NumPrimitives = Section->IndexBuffer.Indices.Num() / TourVfxQuadMeshConstants::VerticesPerTriangle;
				BatchElement.MinVertexIndex = 0;
				BatchElement.MaxVertexIndex = Section->VertexBuffers.PositionVertexBuffer.GetNumVertices() - 1;
				Mesh.ReverseCulling = IsLocalToWorldDeterminantNegative();
				Mesh.Type = PT_TriangleList;
				Mesh.DepthPriorityGroup = SDPG_World;
				Mesh.bCanApplyViewModeOverrides = false;
				Collector.AddMesh(ViewIndex, Mesh);
			}
		}
	}

	virtual FPrimitiveViewRelevance GetViewRelevance(const FSceneView* View) const override
	{
		FPrimitiveViewRelevance Result;
		Result.bDrawRelevance = IsShown(View);
		Result.bShadowRelevance = IsShadowCast(View);
		Result.bDynamicRelevance = true;
		Result.bRenderInMainPass = ShouldRenderInMainPass();
		Result.bUsesLightingChannels = GetLightingChannelMask() != GetDefaultLightingChannelMask();
		Result.bRenderCustomDepth = ShouldRenderCustomDepth();
		Result.bTranslucentSelfShadow = bCastVolumetricTranslucentShadow;
		MaterialRelevance.SetPrimitiveViewRelevance(Result);
		Result.bVelocityRelevance = DrawsVelocity() && Result.bOpaque && Result.bRenderInMainPass;
		return Result;
	}

	virtual bool CanBeOccluded() const override
	{
		return !MaterialRelevance.bDisableDepthTest;
	}

	virtual uint32 GetMemoryFootprint() const override
	{
		return sizeof(*this) + GetAllocatedSize();
	}

	uint32 GetAllocatedSize() const
	{
		return FPrimitiveSceneProxy::GetAllocatedSize();
	}

#if RHI_RAYTRACING
	// P1.1-A invariant: dynamic unlit VFX quad meshes are NEVER ray-tracing relevant and
	// NEVER allocate or rebuild DX12 HWRT BLAS on per-frame vertex uploads.
	virtual bool IsRayTracingRelevant() const override { return false; }
	virtual bool HasRayTracingRepresentation() const override { return false; }
#endif

private:
	TArray<FTourVfxQuadProxySection*> Sections;
	FMaterialRelevance MaterialRelevance;
};

UTourVfxQuadMeshComponent::UTourVfxQuadMeshComponent(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	PrimaryComponentTick.bCanEverTick = false;
	SetMobility(EComponentMobility::Movable);
	SetCollisionEnabled(ECollisionEnabled::NoCollision);
	SetGenerateOverlapEvents(false);
	SetCanEverAffectNavigation(false);
	SetCastShadow(false);
	bCastDynamicShadow = false;
	bCastStaticShadow = false;
	bCastContactShadow = false;
	bAffectDistanceFieldLighting = false;
	bAffectDynamicIndirectLighting = false;
	bAffectIndirectLightingWhileHidden = false;
	bReceivesDecals = false;
	bRenderInMainPass = true;
	bRenderInDepthPass = false;
	bVisibleInRayTracing = false;
}

void UTourVfxQuadMeshComponent::CreateMeshSection_LinearColor(
	int32 SectionIndex,
	const TArray<FVector>& Vertices,
	const TArray<int32>& Triangles,
	const TArray<FVector>& Normals,
	const TArray<FVector2D>& UV0,
	const TArray<FVector2D>& UV1,
	const TArray<FLinearColor>& VertexColors,
	bool bSRGBConversion)
{
	if (SectionIndex < 0)
	{
		return;
	}
	if (SectionIndex >= Sections.Num())
	{
		Sections.SetNum(SectionIndex + 1, EAllowShrinking::No);
	}

	FTourVfxQuadSection& NewSection = Sections[SectionIndex];
	NewSection.Reset();

	const int32 NumVerts = Vertices.Num();
	if (NumVerts <= 0)
	{
		UpdateLocalBounds();
		MarkRenderStateDirty();
		return;
	}

	const bool bHasNormals = (Normals.Num() == NumVerts);
	const bool bHasUV0     = (UV0.Num() == NumVerts);
	const bool bHasUV1     = (UV1.Num() == NumVerts);
	const bool bHasColors  = (VertexColors.Num() == NumVerts);
	const FColor DefaultColor(
		TourVfxQuadMeshConstants::DefaultWhiteChannel,
		TourVfxQuadMeshConstants::DefaultWhiteChannel,
		TourVfxQuadMeshConstants::DefaultWhiteChannel,
		TourVfxQuadMeshConstants::DefaultWhiteChannel);

	NewSection.Vertices.SetNumUninitialized(NumVerts);
	for (int32 VertIdx = 0; VertIdx < NumVerts; ++VertIdx)
	{
		FTourVfxQuadVertex& Dst = NewSection.Vertices[VertIdx];
		const FVector& Pos = Vertices[VertIdx];
		Dst.Position = FVector3f(Pos);
		Dst.Normal   = bHasNormals ? FVector3f(Normals[VertIdx]) : FVector3f::UpVector;
		Dst.UV0      = bHasUV0 ? FVector2f(UV0[VertIdx]) : FVector2f::ZeroVector;
		Dst.UV1      = bHasUV1 ? FVector2f(UV1[VertIdx]) : FVector2f::ZeroVector;
		Dst.Color    = bHasColors ? VertexColors[VertIdx].ToFColor(bSRGBConversion) : DefaultColor;
		NewSection.SectionLocalBox += Pos;
	}

	const int32 MaxIndex = NumVerts - 1;
	const int32 NumTriIndices = (Triangles.Num() / TourVfxQuadMeshConstants::VerticesPerTriangle)
		* TourVfxQuadMeshConstants::VerticesPerTriangle;
	NewSection.Indices.Reserve(NumTriIndices);
	for (int32 Idx = 0; Idx < NumTriIndices; Idx += TourVfxQuadMeshConstants::VerticesPerTriangle)
	{
		const int32 A = FMath::Clamp(Triangles[Idx + 0], 0, MaxIndex);
		const int32 B = FMath::Clamp(Triangles[Idx + 1], 0, MaxIndex);
		const int32 C = FMath::Clamp(Triangles[Idx + 2], 0, MaxIndex);
		if (A != B && A != C && B != C)
		{
			NewSection.Indices.Add(static_cast<uint32>(A));
			NewSection.Indices.Add(static_cast<uint32>(B));
			NewSection.Indices.Add(static_cast<uint32>(C));
		}
	}

	UpdateLocalBounds();
	MarkRenderStateDirty();
}

void UTourVfxQuadMeshComponent::UpdateMeshSection_LinearColor(
	int32 SectionIndex,
	const TArray<FVector>& Vertices,
	const TArray<FVector>& Normals,
	const TArray<FVector2D>& UV0,
	const TArray<FVector2D>& UV1,
	const TArray<FLinearColor>& VertexColors,
	bool bSRGBConversion)
{
	if (!Sections.IsValidIndex(SectionIndex))
	{
		return;
	}

	FTourVfxQuadSection& Section = Sections[SectionIndex];
	const int32 NumVerts = Vertices.Num();
	if (NumVerts != Section.Vertices.Num() || NumVerts <= 0)
	{
		return;
	}

	const bool bHasNormals = (Normals.Num() == NumVerts);
	const bool bHasUV0     = (UV0.Num() == NumVerts);
	const bool bHasUV1     = (UV1.Num() == NumVerts);
	const bool bHasColors  = (VertexColors.Num() == NumVerts);

	Section.SectionLocalBox.Init();
	for (int32 VertIdx = 0; VertIdx < NumVerts; ++VertIdx)
	{
		FTourVfxQuadVertex& Dst = Section.Vertices[VertIdx];
		const FVector& Pos = Vertices[VertIdx];
		Dst.Position = FVector3f(Pos);
		if (bHasNormals)
		{
			Dst.Normal = FVector3f(Normals[VertIdx]);
		}
		if (bHasUV0)
		{
			Dst.UV0 = FVector2f(UV0[VertIdx]);
		}
		if (bHasUV1)
		{
			Dst.UV1 = FVector2f(UV1[VertIdx]);
		}
		if (bHasColors)
		{
			Dst.Color = VertexColors[VertIdx].ToFColor(bSRGBConversion);
		}
		Section.SectionLocalBox += Pos;
	}

	if (SceneProxy && !IsRenderStateDirty())
	{
		FTourVfxQuadSectionUpdateData* SectionData = new FTourVfxQuadSectionUpdateData();
		SectionData->TargetSection = SectionIndex;
		SectionData->NewVertexBuffer = Section.Vertices;

		FTourVfxQuadMeshSceneProxy* VfxProxy = static_cast<FTourVfxQuadMeshSceneProxy*>(SceneProxy);
		ENQUEUE_RENDER_COMMAND(FTourVfxQuadSectionUpdate)(
			[VfxProxy, SectionData](FRHICommandListImmediate& RHICmdList)
			{
				VfxProxy->UpdateSection_RenderThread(RHICmdList, SectionData);
			});
	}

	UpdateLocalBounds();
}

void UTourVfxQuadMeshComponent::ClearMeshSection(int32 SectionIndex)
{
	if (Sections.IsValidIndex(SectionIndex))
	{
		Sections[SectionIndex].Reset();
		UpdateLocalBounds();
		MarkRenderStateDirty();
	}
}

void UTourVfxQuadMeshComponent::ClearAllMeshSections()
{
	Sections.Empty();
	UpdateLocalBounds();
	MarkRenderStateDirty();
}

void UTourVfxQuadMeshComponent::SetMeshSectionVisible(int32 SectionIndex, bool bNewVisibility)
{
	if (!Sections.IsValidIndex(SectionIndex))
	{
		return;
	}

	Sections[SectionIndex].bSectionVisible = bNewVisibility;
	if (SceneProxy && !IsRenderStateDirty())
	{
		FTourVfxQuadMeshSceneProxy* VfxProxy = static_cast<FTourVfxQuadMeshSceneProxy*>(SceneProxy);
		ENQUEUE_RENDER_COMMAND(FTourVfxQuadSectionVisibilityUpdate)(
			[VfxProxy, SectionIndex, bNewVisibility](FRHICommandListImmediate&)
			{
				VfxProxy->SetSectionVisibility_RenderThread(SectionIndex, bNewVisibility);
			});
	}
}

bool UTourVfxQuadMeshComponent::IsMeshSectionVisible(int32 SectionIndex) const
{
	return Sections.IsValidIndex(SectionIndex) ? Sections[SectionIndex].bSectionVisible : false;
}

FPrimitiveSceneProxy* UTourVfxQuadMeshComponent::CreateSceneProxy()
{
	return new FTourVfxQuadMeshSceneProxy(this);
}

int32 UTourVfxQuadMeshComponent::GetNumMaterials() const
{
	return FMath::Max(Sections.Num(), OverrideMaterials.Num());
}

FBoxSphereBounds UTourVfxQuadMeshComponent::CalcBounds(const FTransform& LocalToWorld) const
{
	FBoxSphereBounds Ret(LocalBounds.TransformBy(LocalToWorld));
	Ret.BoxExtent *= BoundsScale;
	Ret.SphereRadius *= BoundsScale;
	return Ret;
}

void UTourVfxQuadMeshComponent::UpdateLocalBounds()
{
	FBox LocalBox(ForceInit);
	for (const FTourVfxQuadSection& Section : Sections)
	{
		if (Section.SectionLocalBox.IsValid)
		{
			LocalBox += Section.SectionLocalBox;
		}
	}

	LocalBounds = LocalBox.IsValid
		? FBoxSphereBounds(LocalBox)
		: FBoxSphereBounds(FVector::ZeroVector, FVector::ZeroVector, 0.0f);

	UpdateBounds();
	MarkRenderTransformDirty();
}
