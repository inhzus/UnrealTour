#include "TourVfxQuadMeshComponent.h"

#include "Containers/Queue.h"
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
	int32 ActiveQuadCount = INDEX_NONE;
	bool bSectionVisible = true;

	explicit FTourVfxQuadProxySection(ERHIFeatureLevel::Type InFeatureLevel)
		: VertexFactory(InFeatureLevel, "FTourVfxQuadProxySection")
	{
	}
};

struct FTourVfxQuadSectionUpdateData
{
	int32 TargetSection = 0;
	int32 UploadVertexCount = 0;
	int32 ActiveQuadCount = INDEX_NONE;
	bool bUnlitCompact = true;
	bool bHasTexCoordUpdate = true;
	TArray<FTourVfxQuadVertex> NewVertexBuffer;
};

struct FTourVfxQuadUploadPool
{
	TQueue<FTourVfxQuadSectionUpdateData*, EQueueMode::Mpsc> FreeList;

	~FTourVfxQuadUploadPool()
	{
		FTourVfxQuadSectionUpdateData* Item = nullptr;
		while (FreeList.Dequeue(Item))
		{
			delete Item;
		}
	}

	FTourVfxQuadSectionUpdateData* Acquire(bool& bOutReused)
	{
		FTourVfxQuadSectionUpdateData* Item = nullptr;
		if (FreeList.Dequeue(Item) && Item != nullptr)
		{
			bOutReused = true;
			return Item;
		}
		bOutReused = false;
		return new FTourVfxQuadSectionUpdateData();
	}

	void Recycle(FTourVfxQuadSectionUpdateData* Item)
	{
		if (Item != nullptr)
		{
			FreeList.Enqueue(Item);
		}
	}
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
		, UploadPool(Component->UploadPool)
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
			NewSection->ActiveQuadCount = SrcSection.ActiveQuadCount;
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
			const int32 BufferNumVerts = static_cast<int32>(Section->VertexBuffers.PositionVertexBuffer.GetNumVertices());
			const int32 UploadVerts = FMath::Clamp(SectionData->UploadVertexCount, 0, FMath::Min(BufferNumVerts, SectionData->NewVertexBuffer.Num()));
			Section->ActiveQuadCount = SectionData->ActiveQuadCount;

			if (UploadVerts > 0)
			{
				if (SectionData->bUnlitCompact)
				{
					// Wave 2.2B (B1): Write Position & Color directly into write-only RHI upload buffers
					// for active prefix [0, UploadVerts), eliminating redundant CPU shadow-buffer double copies.
					const FTourVfxQuadVertex* SrcVerts = SectionData->NewVertexBuffer.GetData();

					{
						auto& VB = Section->VertexBuffers.PositionVertexBuffer;
						const uint32 Stride = VB.GetStride();
						const uint32 SizeBytes = static_cast<uint32>(UploadVerts) * Stride;
						void* Data = RHICmdList.LockBuffer(VB.VertexBufferRHI, 0, SizeBytes, RLM_WriteOnly);
						if (Stride == sizeof(FVector3f))
						{
							FVector3f* DstPos = static_cast<FVector3f*>(Data);
							for (int32 VertIdx = 0; VertIdx < UploadVerts; ++VertIdx)
							{
								DstPos[VertIdx] = SrcVerts[VertIdx].Position;
							}
						}
						else
						{
							for (int32 VertIdx = 0; VertIdx < UploadVerts; ++VertIdx)
							{
								VB.VertexPosition(VertIdx) = SrcVerts[VertIdx].Position;
							}
							FMemory::Memcpy(Data, VB.GetVertexData(), SizeBytes);
						}
						RHICmdList.UnlockBuffer(VB.VertexBufferRHI);
					}

					{
						auto& VB = Section->VertexBuffers.ColorVertexBuffer;
						const uint32 Stride = VB.GetStride();
						const uint32 SizeBytes = static_cast<uint32>(UploadVerts) * Stride;
						void* Data = RHICmdList.LockBuffer(VB.VertexBufferRHI, 0, SizeBytes, RLM_WriteOnly);
						if (Stride == sizeof(FColor))
						{
							FColor* DstCol = static_cast<FColor*>(Data);
							for (int32 VertIdx = 0; VertIdx < UploadVerts; ++VertIdx)
							{
								DstCol[VertIdx] = SrcVerts[VertIdx].Color;
							}
						}
						else
						{
							for (int32 VertIdx = 0; VertIdx < UploadVerts; ++VertIdx)
							{
								VB.VertexColor(VertIdx) = SrcVerts[VertIdx].Color;
							}
							FMemory::Memcpy(Data, VB.GetVertexData(), SizeBytes);
						}
						RHICmdList.UnlockBuffer(VB.VertexBufferRHI);
					}

					if (SectionData->bHasTexCoordUpdate)
					{
						auto& VB = Section->VertexBuffers.StaticMeshVertexBuffer;
						for (int32 VertIdx = 0; VertIdx < UploadVerts; ++VertIdx)
						{
							VB.SetVertexUV(VertIdx, 0, SrcVerts[VertIdx].UV0);
							VB.SetVertexUV(VertIdx, 1, SrcVerts[VertIdx].UV1);
						}
						const uint32 FullTexBytes = VB.GetTexCoordSize();
						const uint32 TexStrideBytes = (BufferNumVerts > 0) ? (FullTexBytes / static_cast<uint32>(BufferNumVerts)) : 0u;
						const uint32 TexCoordBytes = FMath::Min(FullTexBytes, static_cast<uint32>(UploadVerts) * TexStrideBytes);
						if (TexCoordBytes > 0u)
						{
							void* TexCoordData = RHICmdList.LockBuffer(VB.TexCoordVertexBuffer.VertexBufferRHI, 0, TexCoordBytes, RLM_WriteOnly);
							FMemory::Memcpy(TexCoordData, VB.GetTexCoordData(), TexCoordBytes);
							RHICmdList.UnlockBuffer(VB.TexCoordVertexBuffer.VertexBufferRHI);
						}
					}
				}
				else
				{
					for (int32 VertIdx = 0; VertIdx < UploadVerts; ++VertIdx)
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
						const uint32 SizeBytes = static_cast<uint32>(UploadVerts) * VB.GetStride();
						void* Data = RHICmdList.LockBuffer(VB.VertexBufferRHI, 0, SizeBytes, RLM_WriteOnly);
						FMemory::Memcpy(Data, VB.GetVertexData(), SizeBytes);
						RHICmdList.UnlockBuffer(VB.VertexBufferRHI);
					}

					{
						auto& VB = Section->VertexBuffers.ColorVertexBuffer;
						const uint32 SizeBytes = static_cast<uint32>(UploadVerts) * VB.GetStride();
						void* Data = RHICmdList.LockBuffer(VB.VertexBufferRHI, 0, SizeBytes, RLM_WriteOnly);
						FMemory::Memcpy(Data, VB.GetVertexData(), SizeBytes);
						RHICmdList.UnlockBuffer(VB.VertexBufferRHI);
					}

					{
						auto& VB = Section->VertexBuffers.StaticMeshVertexBuffer;
						const uint32 FullTangentBytes = VB.GetTangentSize();
						const uint32 TangentStrideBytes = (BufferNumVerts > 0) ? (FullTangentBytes / static_cast<uint32>(BufferNumVerts)) : 0u;
						const uint32 TangentBytes = FMath::Min(FullTangentBytes, static_cast<uint32>(UploadVerts) * TangentStrideBytes);
						if (TangentBytes > 0u)
						{
							void* TangentData = RHICmdList.LockBuffer(VB.TangentsVertexBuffer.VertexBufferRHI, 0, TangentBytes, RLM_WriteOnly);
							FMemory::Memcpy(TangentData, VB.GetTangentData(), TangentBytes);
							RHICmdList.UnlockBuffer(VB.TangentsVertexBuffer.VertexBufferRHI);
						}

						const uint32 FullTexBytes = VB.GetTexCoordSize();
						const uint32 TexStrideBytes = (BufferNumVerts > 0) ? (FullTexBytes / static_cast<uint32>(BufferNumVerts)) : 0u;
						const uint32 TexCoordBytes = FMath::Min(FullTexBytes, static_cast<uint32>(UploadVerts) * TexStrideBytes);
						if (TexCoordBytes > 0u)
						{
							void* TexCoordData = RHICmdList.LockBuffer(VB.TexCoordVertexBuffer.VertexBufferRHI, 0, TexCoordBytes, RLM_WriteOnly);
							FMemory::Memcpy(TexCoordData, VB.GetTexCoordData(), TexCoordBytes);
							RHICmdList.UnlockBuffer(VB.TexCoordVertexBuffer.VertexBufferRHI);
						}
					}
				}
			}
		}

		if (UploadPool.IsValid())
		{
			UploadPool->Recycle(SectionData);
		}
		else
		{
			delete SectionData;
		}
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

			const int32 TotalPrimitives = Section->IndexBuffer.Indices.Num() / TourVfxQuadMeshConstants::VerticesPerTriangle;
			const int32 TotalVerts = static_cast<int32>(Section->VertexBuffers.PositionVertexBuffer.GetNumVertices());
			int32 DrawPrimitives = TotalPrimitives;
			int32 DrawMaxVertexIndex = TotalVerts - 1;
			if (Section->ActiveQuadCount >= 0
				&& (TotalVerts % TourVfxQuadMeshConstants::VerticesPerQuad) == 0
				&& Section->IndexBuffer.Indices.Num() == (TotalVerts / TourVfxQuadMeshConstants::VerticesPerQuad) * TourVfxQuadMeshConstants::IndicesPerQuad)
			{
				DrawPrimitives = FMath::Clamp(
					Section->ActiveQuadCount * TourVfxQuadMeshConstants::TrianglesPerQuad,
					0,
					TotalPrimitives);
				if (DrawPrimitives <= 0)
				{
					continue;
				}
				DrawMaxVertexIndex = FMath::Clamp(
					Section->ActiveQuadCount * TourVfxQuadMeshConstants::VerticesPerQuad - 1,
					0,
					TotalVerts - 1);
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
				BatchElement.NumPrimitives = static_cast<uint32>(DrawPrimitives);
				BatchElement.MinVertexIndex = 0;
				BatchElement.MaxVertexIndex = static_cast<uint32>(DrawMaxVertexIndex);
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
	TSharedPtr<FTourVfxQuadUploadPool, ESPMode::ThreadSafe> UploadPool;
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
	UploadPool = MakeShared<FTourVfxQuadUploadPool, ESPMode::ThreadSafe>();
}

void UTourVfxQuadMeshComponent::CreateMeshSection_LinearColor(
	int32 SectionIndex,
	const TArray<FVector>& Vertices,
	const TArray<int32>& Triangles,
	const TArray<FVector>& Normals,
	const TArray<FVector2D>& UV0,
	const TArray<FVector2D>& UV1,
	const TArray<FLinearColor>& VertexColors,
	bool bSRGBConversion,
	int32 ActiveQuadCount)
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
		UpdateLocalBounds(/*bForceTransformDirty=*/true);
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

	const bool bQuadIndexedSection =
		(NumVerts % TourVfxQuadMeshConstants::VerticesPerQuad) == 0 &&
		NewSection.Indices.Num() == (NumVerts / TourVfxQuadMeshConstants::VerticesPerQuad) * TourVfxQuadMeshConstants::IndicesPerQuad;
	int32 BoundsVertLimit = NumVerts;
	if (bQuadIndexedSection && ActiveQuadCount >= 0)
	{
		const int32 TotalQuads = NumVerts / TourVfxQuadMeshConstants::VerticesPerQuad;
		NewSection.ActiveQuadCount = FMath::Clamp(ActiveQuadCount, 0, TotalQuads);
		BoundsVertLimit = NewSection.ActiveQuadCount * TourVfxQuadMeshConstants::VerticesPerQuad;
	}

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
		if (VertIdx < BoundsVertLimit)
		{
			NewSection.SectionLocalBox += Pos;
		}
	}
	if (BoundsVertLimit == 0 && NumVerts > 0)
	{
		NewSection.SectionLocalBox += Vertices[0];
	}

	UpdateLocalBounds(/*bForceTransformDirty=*/true);
	MarkRenderStateDirty();
}

int32 UTourVfxQuadMeshComponent::ResolveActiveQuadCount(
	const TArray<FVector>& Vertices,
	int32 RequestedActiveQuadCount)
{
	using namespace TourVfxQuadMeshConstants;
	const int32 NumVerts = Vertices.Num();
	if (NumVerts <= 0 || (NumVerts % VerticesPerQuad) != 0)
	{
		return INDEX_NONE;
	}
	const int32 TotalQuads = NumVerts / VerticesPerQuad;
	if (RequestedActiveQuadCount >= 0)
	{
		return FMath::Clamp(RequestedActiveQuadCount, 0, TotalQuads);
	}

	// Automatically trim trailing collapsed quads (P0 == P1 == P2 == P3) written by pooled VFX
	// emitters (SmokePlumePool, WetSprayPool, SkidmarkRibbonPool) so callers immediately gain
	// compact prefix locking & GPU draw-primitive reduction without modifying VFX emitter files.
	for (int32 QuadIdx = TotalQuads - 1; QuadIdx >= 0; --QuadIdx)
	{
		const int32 BaseV = QuadIdx * VerticesPerQuad;
		const FVector& P0 = Vertices[BaseV + 0];
		const bool bCollapsed =
			FVector::DistSquared(P0, Vertices[BaseV + 1]) <= double(CollapsedQuadTolSqCm2) &&
			FVector::DistSquared(P0, Vertices[BaseV + 2]) <= double(CollapsedQuadTolSqCm2) &&
			FVector::DistSquared(P0, Vertices[BaseV + 3]) <= double(CollapsedQuadTolSqCm2);
		if (!bCollapsed)
		{
			return QuadIdx + 1;
		}
	}
	return 0;
}

void UTourVfxQuadMeshComponent::UpdateMeshSection_LinearColor(
	int32 SectionIndex,
	const TArray<FVector>& Vertices,
	const TArray<FVector>& Normals,
	const TArray<FVector2D>& UV0,
	const TArray<FVector2D>& UV1,
	const TArray<FLinearColor>& VertexColors,
	bool bSRGBConversion,
	int32 ActiveQuadCount)
{
	using namespace TourVfxQuadMeshConstants;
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

	const bool bCompact = bUnlitCompactVertexUpdate;
	const bool bHasNormals = !bCompact && (Normals.Num() == NumVerts);
	const bool bHasUV0     = (UV0.Num() == NumVerts);
	const bool bHasUV1     = (UV1.Num() == NumVerts);
	const bool bHasColors  = (VertexColors.Num() == NumVerts);
	const bool bHasTexCoords = bHasUV0 || bHasUV1;

	const bool bQuadIndexedSection =
		(NumVerts % VerticesPerQuad) == 0 &&
		Section.Indices.Num() == (NumVerts / VerticesPerQuad) * IndicesPerQuad;

	int32 ResolvedActiveQuads = INDEX_NONE;
	int32 UploadVerts = NumVerts;
	if (bCompact && bQuadIndexedSection)
	{
		ResolvedActiveQuads = ResolveActiveQuadCount(Vertices, ActiveQuadCount);
		if (ResolvedActiveQuads >= 0)
		{
			UploadVerts = FMath::Clamp(ResolvedActiveQuads * VerticesPerQuad, 0, NumVerts);
		}
	}
	Section.ActiveQuadCount = ResolvedActiveQuads;

	Section.SectionLocalBox.Init();
	for (int32 VertIdx = 0; VertIdx < UploadVerts; ++VertIdx)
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
	if (UploadVerts == 0 && NumVerts > 0)
	{
		Section.SectionLocalBox += Vertices[0];
	}

	// Update diagnostic stats so Perf12 guardrails can verify zero-tangent-lock and prefix vertex count.
	++UpdateStats.TotalUpdateCount;
	UpdateStats.LastTotalVertexCount = NumVerts;
	UpdateStats.LastUploadedVertexCount = UploadVerts;
	UpdateStats.LastActiveQuadCount = (ResolvedActiveQuads >= 0) ? ResolvedActiveQuads : (NumVerts / VerticesPerQuad);
	if (UploadVerts > 0)
	{
		++UpdateStats.PositionBufferLockCount;
		if (bHasTexCoords || !bCompact)
		{
			++UpdateStats.TexCoordBufferLockCount;
		}
		if (!bCompact)
		{
			++UpdateStats.TangentBufferLockCount;
		}
	}

	if (SceneProxy && !IsRenderStateDirty())
	{
		if (!UploadPool.IsValid())
		{
			UploadPool = MakeShared<FTourVfxQuadUploadPool, ESPMode::ThreadSafe>();
		}
		bool bReusedUpload = false;
		FTourVfxQuadSectionUpdateData* SectionData = UploadPool->Acquire(bReusedUpload);
		if (bReusedUpload)
		{
			++UpdateStats.PooledUploadReuseCount;
		}
		SectionData->TargetSection = SectionIndex;
		SectionData->UploadVertexCount = UploadVerts;
		SectionData->ActiveQuadCount = ResolvedActiveQuads;
		SectionData->bUnlitCompact = bCompact;
		SectionData->bHasTexCoordUpdate = bHasTexCoords;
		SectionData->NewVertexBuffer.SetNumUninitialized(UploadVerts, EAllowShrinking::No);
		if (UploadVerts > 0)
		{
			FMemory::Memcpy(
				SectionData->NewVertexBuffer.GetData(),
				Section.Vertices.GetData(),
				sizeof(FTourVfxQuadVertex) * UploadVerts);
		}

		FTourVfxQuadMeshSceneProxy* VfxProxy = static_cast<FTourVfxQuadMeshSceneProxy*>(SceneProxy);
		ENQUEUE_RENDER_COMMAND(FTourVfxQuadSectionUpdate)(
			[VfxProxy, SectionData](FRHICommandListImmediate& RHICmdList)
			{
				VfxProxy->UpdateSection_RenderThread(RHICmdList, SectionData);
			});
	}

	UpdateLocalBounds(/*bForceTransformDirty=*/false);
}

void UTourVfxQuadMeshComponent::ClearMeshSection(int32 SectionIndex)
{
	if (Sections.IsValidIndex(SectionIndex))
	{
		Sections[SectionIndex].Reset();
		UpdateLocalBounds(/*bForceTransformDirty=*/true);
		MarkRenderStateDirty();
	}
}

void UTourVfxQuadMeshComponent::ClearAllMeshSections()
{
	Sections.Empty();
	UpdateLocalBounds(/*bForceTransformDirty=*/true);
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

void UTourVfxQuadMeshComponent::UpdateLocalBounds(bool bForceTransformDirty)
{
	using namespace TourVfxQuadMeshConstants;
	FBox LocalBox(ForceInit);
	for (const FTourVfxQuadSection& Section : Sections)
	{
		if (Section.SectionLocalBox.IsValid)
		{
			LocalBox += Section.SectionLocalBox;
		}
	}

	if (!bForceTransformDirty && bHasRegisteredBounds && LocalBox.IsValid && RegisteredLocalBox.IsInsideOrOn(LocalBox))
	{
		return;
	}

	if (LocalBox.IsValid)
	{
		RegisteredLocalBox = bForceTransformDirty
			? LocalBox
			: LocalBox.ExpandBy(FVector(BoundsHysteresisPadXYCm, BoundsHysteresisPadXYCm, BoundsHysteresisPadZCm));
		bHasRegisteredBounds = true;
		LocalBounds = FBoxSphereBounds(RegisteredLocalBox);
	}
	else
	{
		RegisteredLocalBox.Init();
		bHasRegisteredBounds = false;
		LocalBounds = FBoxSphereBounds(FVector::ZeroVector, FVector::ZeroVector, 0.0f);
	}

	++UpdateStats.TransformDirtyCount;
	UpdateBounds();
	MarkRenderTransformDirty();
}
