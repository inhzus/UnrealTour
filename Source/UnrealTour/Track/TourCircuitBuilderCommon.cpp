#include "TourCircuitBuilderCommon.h"
#include "TourTrack.h"
#include "TourTrackCache.h"
#include "TourTrackSceneryCommon.h"
#include "Async/ParallelFor.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "ProceduralMeshComponent.h"

namespace TourCircuit
{
namespace
{
constexpr uint8 CircuitMaxDistThirds = 240u; // 240 * 0.25 m = 60.0 m at 75 cm cell pitch

void ComputeChamferDistanceField(
	const TArray<uint8>& Flags,
	int32 NX,
	int32 NY,
	uint8 TargetMask,
	bool bZeroIsTarget,
	TArray<uint8>& OutDist)
{
	OutDist.SetNumUninitialized(NX * NY);
	for (int32 I = 0; I < NX * NY; ++I)
	{
		const bool bHit = bZeroIsTarget ? (Flags[I] == 0u) : ((Flags[I] & TargetMask) != 0u);
		OutDist[I] = bHit ? 0u : CircuitMaxDistThirds;
	}
	for (int32 Iy = 0; Iy < NY; ++Iy)
	{
		const int32 Row = Iy * NX;
		for (int32 Ix = 0; Ix < NX; ++Ix)
		{
			uint8 D = OutDist[Row + Ix];
			if (D == 0u) continue;
			if (Ix > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(CircuitMaxDistThirds, OutDist[Row + Ix - 1] + 3)));
			if (Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(CircuitMaxDistThirds, OutDist[Row - NX + Ix] + 3)));
			if (Ix > 0 && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(CircuitMaxDistThirds, OutDist[Row - NX + Ix - 1] + 4)));
			if (Ix + 1 < NX && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(CircuitMaxDistThirds, OutDist[Row - NX + Ix + 1] + 4)));
			OutDist[Row + Ix] = D;
		}
	}
	for (int32 Iy = NY - 1; Iy >= 0; --Iy)
	{
		const int32 Row = Iy * NX;
		for (int32 Ix = NX - 1; Ix >= 0; --Ix)
		{
			uint8 D = OutDist[Row + Ix];
			if (D == 0u) continue;
			if (Ix + 1 < NX) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(CircuitMaxDistThirds, OutDist[Row + Ix + 1] + 3)));
			if (Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(CircuitMaxDistThirds, OutDist[Row + NX + Ix] + 3)));
			if (Ix + 1 < NX && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(CircuitMaxDistThirds, OutDist[Row + NX + Ix + 1] + 4)));
			if (Ix > 0 && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(CircuitMaxDistThirds, OutDist[Row + NX + Ix - 1] + 4)));
			OutDist[Row + Ix] = D;
		}
	}
}

float SampleChamferBilinearM(const TArray<uint8>& Field, int32 NX, int32 NY, double Gx, double Gy)
{
	const double Cx = FMath::Clamp(Gx, 0.0, double(NX - 1));
	const double Cy = FMath::Clamp(Gy, 0.0, double(NY - 1));
	const int32 X0 = FMath::FloorToInt(Cx);
	const int32 Y0 = FMath::FloorToInt(Cy);
	const int32 X1 = FMath::Min(X0 + 1, NX - 1);
	const int32 Y1 = FMath::Min(Y0 + 1, NY - 1);
	const double Fx = Cx - X0;
	const double Fy = Cy - Y0;
	const double D00 = Field[Y0 * NX + X0];
	const double D10 = Field[Y0 * NX + X1];
	const double D01 = Field[Y1 * NX + X0];
	const double D11 = Field[Y1 * NX + X1];
	const double Top = D00 + (D10 - D00) * Fx;
	const double Bot = D01 + (D11 - D01) * Fx;
	return float((Top + (Bot - Top) * Fy) * FCircuitGroundMask::DistUnitM);
}
} // namespace

void FCircuitGroundMask::Initialize(const FBox& SurveyBoundsCm)
{
	constexpr double PadCm = 16000.0;
	MinX = FMath::FloorToDouble((SurveyBoundsCm.Min.X - PadCm) / CellCm) * CellCm;
	MaxX = FMath::CeilToDouble((SurveyBoundsCm.Max.X + PadCm) / CellCm) * CellCm;
	MinY = FMath::FloorToDouble((SurveyBoundsCm.Min.Y - PadCm) / CellCm) * CellCm;
	MaxY = FMath::CeilToDouble((SurveyBoundsCm.Max.Y + PadCm) / CellCm) * CellCm;
	NX = FMath::CeilToInt((MaxX - MinX) / CellCm) + 1;
	NY = FMath::CeilToInt((MaxY - MinY) / CellCm) + 1;
	Flags.Init(0u, NX * NY);
	bBuilt = false;
}

void FCircuitGroundMask::MarkTriangle(const FVector& A, const FVector& B, const FVector& C, uint8 Flag)
{
	if (Flags.IsEmpty() || Flag == 0u) return;
	const double LoX = FMath::Min3(A.X, B.X, C.X);
	const double HiX = FMath::Max3(A.X, B.X, C.X);
	const double LoY = FMath::Min3(A.Y, B.Y, C.Y);
	const double HiY = FMath::Max3(A.Y, B.Y, C.Y);
	if (HiX < MinX || LoX > MaxX || HiY < MinY || LoY > MaxY) return;

	const int32 Ix0 = FMath::Clamp(FMath::FloorToInt((LoX - MinX) / CellCm), 0, NX - 1);
	const int32 Ix1 = FMath::Clamp(FMath::FloorToInt((HiX - MinX) / CellCm), 0, NX - 1);
	const int32 Iy0 = FMath::Clamp(FMath::FloorToInt((LoY - MinY) / CellCm), 0, NY - 1);
	const int32 Iy1 = FMath::Clamp(FMath::FloorToInt((HiY - MinY) / CellCm), 0, NY - 1);

	const double ABx = B.X - A.X, ABy = B.Y - A.Y;
	const double BCx = C.X - B.X, BCy = C.Y - B.Y;
	const double CAx = A.X - C.X, CAy = A.Y - C.Y;
	const double Area2 = ABx * (C.Y - A.Y) - ABy * (C.X - A.X);
	if (FMath::Abs(Area2) < 1.0)
	{
		for (int32 Iy = Iy0; Iy <= Iy1; ++Iy)
			for (int32 Ix = Ix0; Ix <= Ix1; ++Ix)
				Flags[Iy * NX + Ix] |= Flag;
		return;
	}
	const double Sign = Area2 > 0.0 ? 1.0 : -1.0;
	const double PadFactor = (Flag == FlagStructure) ? 0.55 : 0.18;
	const double PadAB = PadFactor * CellCm * FMath::Sqrt(ABx * ABx + ABy * ABy);
	const double PadBC = PadFactor * CellCm * FMath::Sqrt(BCx * BCx + BCy * BCy);
	const double PadCA = PadFactor * CellCm * FMath::Sqrt(CAx * CAx + CAy * CAy);

	for (int32 Iy = Iy0; Iy <= Iy1; ++Iy)
	{
		const double Py = MinY + (Iy + 0.5) * CellCm;
		const int32 Row = Iy * NX;
		for (int32 Ix = Ix0; Ix <= Ix1; ++Ix)
		{
			const double Px = MinX + (Ix + 0.5) * CellCm;
			if (Sign * (ABx * (Py - A.Y) - ABy * (Px - A.X)) < -PadAB) continue;
			if (Sign * (BCx * (Py - B.Y) - BCy * (Px - B.X)) < -PadBC) continue;
			if (Sign * (CAx * (Py - C.Y) - CAy * (Px - C.X)) < -PadCA) continue;
			Flags[Row + Ix] |= Flag;
		}
	}
}

void FCircuitGroundMask::MarkBatch(const FBatch& Batch, uint8 Flag, const FBox2D* SkipHighAabbCm, double SkipMinZCm)
{
	if (Flag == 0u || Flags.IsEmpty()) return;
	for (int32 I = 0; I + 2 < Batch.Indices.Num(); I += 3)
	{
		const FVector& A = Batch.Points[Batch.Indices[I]];
		const FVector& B = Batch.Points[Batch.Indices[I + 1]];
		const FVector& C = Batch.Points[Batch.Indices[I + 2]];
		if (SkipHighAabbCm != nullptr)
		{
			const double MinTriZ = FMath::Min3(A.Z, B.Z, C.Z);
			if (MinTriZ >= SkipMinZCm)
			{
				const FVector2D Mid((A.X + B.X + C.X) / 3.0, (A.Y + B.Y + C.Y) / 3.0);
				if (SkipHighAabbCm->IsInsideOrOn(Mid))
				{
					continue;
				}
			}
		}
		MarkTriangle(A, B, C, Flag);
	}
}

void FCircuitGroundMask::Finalize()
{
	if (Flags.IsEmpty()) return;
	ParallelFor(4, [this](int32 JobIdx)
	{
		switch (JobIdx)
		{
		case 0: ComputeChamferDistanceField(Flags, NX, NY, FlagPaved | FlagGravel | FlagRoad, false, DistBorder); break;
		case 1: ComputeChamferDistanceField(Flags, NX, NY, FlagStructure, false, DistBarrier); break;
		case 2: ComputeChamferDistanceField(Flags, NX, NY, FlagGravel, false, DistGravel); break;
		case 3: ComputeChamferDistanceField(Flags, NX, NY, 0u, true, DistGrass); break;
		default: break;
		}
	});
	bBuilt = true;
}

uint8 FCircuitGroundMask::SampleFlags(double X, double Y) const
{
	if (Flags.IsEmpty()) return 0u;
	const int32 Ix = FMath::FloorToInt((X - MinX) / CellCm);
	const int32 Iy = FMath::FloorToInt((Y - MinY) / CellCm);
	if (Ix < 0 || Ix >= NX || Iy < 0 || Iy >= NY) return 0u;
	return Flags[Iy * NX + Ix];
}

float FCircuitGroundMask::BorderDistM(double X, double Y) const
{
	if (!bBuilt || DistBorder.IsEmpty()) return 999.0f;
	return SampleChamferBilinearM(DistBorder, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

float FCircuitGroundMask::BarrierDistM(double X, double Y) const
{
	if (!bBuilt || DistBarrier.IsEmpty()) return 999.0f;
	return SampleChamferBilinearM(DistBarrier, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

float FCircuitGroundMask::GravelDistM(double X, double Y) const
{
	if (!bBuilt || DistGravel.IsEmpty()) return 999.0f;
	return SampleChamferBilinearM(DistGravel, NX, NY, (X - MinX) / CellCm, (Y - MinY) / CellCm);
}

FLinearColor FCircuitGroundMask::DistanceTextureBounds() const
{
	return FLinearColor(
		float(MinX),
		float(MinY),
		float(1.0 / FMath::Max(1.0, MaxX - MinX)),
		float(1.0 / FMath::Max(1.0, MaxY - MinY)));
}

void FCircuitGroundMask::BuildDistanceTexturePixels(TArray<FColor>& OutPixels) const
{
	OutPixels.Reset();
	if (!bBuilt || DistBorder.IsEmpty() || DistBarrier.IsEmpty() ||
		DistGravel.IsEmpty() || DistGrass.IsEmpty())
	{
		return;
	}

	constexpr int32 Size = 2048;
	OutPixels.SetNumUninitialized(Size * Size);
	FColor* Pixels = OutPixels.GetData();
	const double ScaleX = double(NX - 1) / double(Size);
	const double ScaleY = double(NY - 1) / double(Size);
	ParallelFor(Size, [&](int32 Ty)
	{
		const double Gy = (double(Ty) + 0.5) * ScaleY;
		FColor* RowOut = Pixels + Ty * Size;
		for (int32 Tx = 0; Tx < Size; ++Tx)
		{
			const double Gx = (double(Tx) + 0.5) * ScaleX;
			const float BorderN  = FMath::Clamp(SampleChamferBilinearM(DistBorder,  NX, NY, Gx, Gy) / 16.0f, 0.0f, 1.0f);
			const float BarrierN = FMath::Clamp(SampleChamferBilinearM(DistBarrier, NX, NY, Gx, Gy) / 10.0f, 0.0f, 1.0f);
			const float GravelN  = FMath::Clamp(SampleChamferBilinearM(DistGravel,  NX, NY, Gx, Gy) / 12.0f, 0.0f, 1.0f);
			const float GrassN   = FMath::Clamp(SampleChamferBilinearM(DistGrass,   NX, NY, Gx, Gy) / 32.0f, 0.0f, 1.0f);
			RowOut[Tx] = FColor(
				uint8(FMath::RoundToInt(BorderN  * 255.0f)),
				uint8(FMath::RoundToInt(BarrierN * 255.0f)),
				uint8(FMath::RoundToInt(GravelN  * 255.0f)),
				uint8(FMath::RoundToInt(GrassN   * 255.0f)));
		}
	});
}

UTexture2D* FCircuitGroundMask::CreateDistanceTextureNamed(
	UObject* Outer, const TCHAR* TextureName, const TCHAR* LogCircuitName) const
{
	TArray<FColor> Pixels;
	BuildDistanceTexturePixels(Pixels);
	if (Pixels.IsEmpty())
	{
		return nullptr;
	}
	UTexture2D* Tex = TourTrackCache::CreateGroundMaskTextureFromPixels(Outer, TextureName, 2048, Pixels);
	if (Tex)
	{
		UE_LOG(LogTemp, Display, TEXT("TOUR %s GroundMask distance texture built %dx%d BGRA8 (grid=%dx%d)"),
			LogCircuitName ? LogCircuitName : TEXT("Circuit"), 2048, 2048, NX, NY);
	}
	return Tex;
}

double CircuitEnvelopeWrap(double D, double LengthCm, double Start, double End, double Blend)
{
	double Best = 0.0;
	for (double Shift : {-LengthCm, 0.0, LengthCm})
	{
		const double S = D + Shift;
		const double E = FMath::SmoothStep(Start - Blend, Start, S) *
			(1.0 - FMath::SmoothStep(End, End + Blend, S));
		Best = FMath::Max(Best, E);
	}
	return Best;
}

bool LoadCircuitTerrainFallbackBin(const FString& Path, FElevationFallbackGrid& OutGrid)
{
	TArray<uint8> Bytes;
	if (!FFileHelper::LoadFileToArray(Bytes, *Path) || Bytes.Num() < 40)
	{
		return false;
	}
	if (Bytes[0] != 'S' || Bytes[1] != 'T' || Bytes[2] != 'F' || Bytes[3] != 'B')
	{
		return false;
	}

	uint32 Version = 0;
	double MinXCm = 0.0, MinYCm = 0.0, CellCm = 800.0;
	uint32 NX = 0, NY = 0;
	FMemory::Memcpy(&Version, Bytes.GetData() + 4, 4);
	FMemory::Memcpy(&MinXCm, Bytes.GetData() + 8, 8);
	FMemory::Memcpy(&MinYCm, Bytes.GetData() + 16, 8);
	FMemory::Memcpy(&CellCm, Bytes.GetData() + 24, 8);
	FMemory::Memcpy(&NX, Bytes.GetData() + 32, 4);
	FMemory::Memcpy(&NY, Bytes.GetData() + 36, 4);

	if (Version != 1 || NX < 2 || NY < 2 || CellCm <= 1.0)
	{
		return false;
	}
	const int64 ExpectedPayload = int64(NX) * int64(NY) * int64(sizeof(float));
	if (Bytes.Num() != 40 + ExpectedPayload)
	{
		return false;
	}

	OutGrid.CellCm = CellCm;
	OutGrid.NX = int32(NX);
	OutGrid.NY = int32(NY);
	OutGrid.BoundsCm = FBox2D(
		FVector2D(MinXCm, MinYCm),
		FVector2D(MinXCm + double(NX - 1) * CellCm, MinYCm + double(NY - 1) * CellCm));
	OutGrid.HeightsCm.SetNumUninitialized(int32(NX * NY));
	FMemory::Memcpy(OutGrid.HeightsCm.GetData(), Bytes.GetData() + 40, ExpectedPayload);
	return true;
}

double EvalSurveyRoadSurfaceZCm(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm)
{
	const int32 W = Survey.WrapIndex(Row);
	const double HalfW = Survey.HalfWidthsCm[W];
	const double Camber = Survey.CamberRad[W];
	const double ClampedY = FMath::Clamp(LateralCm, -(HalfW + 215.0), HalfW + 215.0);
	const double BankZ = -ClampedY * FMath::Tan(Camber);
	const double Norm = HalfW > 1e-3 ? FMath::Abs(LateralCm) / HalfW : 1.0;
	const double CrownZ = RoadCrownCm(Norm, Camber);
	return Survey.Line[W].Z + BankZ + CrownZ;
}

FVector EvalSurveyRoadOffsetSurface(const FTourCircuitSurvey& Survey, int32 Row, double LateralCm, double ExtraUpCm)
{
	const int32 W = Survey.WrapIndex(Row);
	const FVector Fwd2D = Survey.Along2D(W);
	const FVector FlatRight(-Fwd2D.Y, Fwd2D.X, 0.0);
	const FVector Base = Survey.Line[W] + FlatRight * LateralCm;
	const double SurfZ = EvalSurveyRoadSurfaceZCm(Survey, W, LateralCm);
	const FVector RoadN = Survey.RoadUp(W);
	return FVector(Base.X, Base.Y, SurfZ) + RoadN * ExtraUpCm;
}

void AppendCircuitQuadWithUV(
	FBatch& Batch,
	const FVector& P0,
	const FVector& P1,
	const FVector& P2,
	const FVector& P3,
	const FLinearColor& Col,
	double U0,
	double U1,
	double V0,
	double V1)
{
	Batch.Quad(P0, P1, P2, P3, Col);
	Batch.UVs.Emplace(U0, V0);
	Batch.UVs.Emplace(U1, V0);
	Batch.UVs.Emplace(U1, V1);
	Batch.UVs.Emplace(U0, V1);
}

void AppendCircuitWallStrip(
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
	float BackShade,
	float BottomShade)
{
	const int32 N = InnerBot.Num();
	if (N < 2) return;
	const int32 SegCount = bClosedLoop ? N : (N - 1);

	for (int32 I = 0; I < SegCount; ++I)
	{
		const int32 J = (I + 1) % N;
		const FLinearColor BaseCol = FaceColors.IsValidIndex(I) ? FaceColors[I] : TrackPalette::BarrierDefaultGray;
		const FLinearColor Col = bAlternateStripes
			? (((I / 2) % 2 == 0) ? StripeColorA : StripeColorB)
			: BaseCol;
		const double U0 = double(I) * 0.5;
		const double U1 = double(I + 1) * 0.5;
		AppendCircuitQuadWithUV(Batch, InnerBot[I], InnerBot[J], InnerTop[J], InnerTop[I], Col, U0, U1, 0.0, 1.0);
		AppendCircuitQuadWithUV(Batch, InnerTop[I], InnerTop[J], OuterTop[J], OuterTop[I], TopColor, U0, U1, 0.0, 0.4);
		AppendCircuitQuadWithUV(Batch, OuterTop[I], OuterTop[J], OuterBot[J], OuterBot[I], BaseCol * BackShade, U0, U1, 0.0, 1.0);
		AppendCircuitQuadWithUV(Batch, OuterBot[I], OuterBot[J], InnerBot[J], InnerBot[I], BaseCol * BottomShade, U0, U1, 0.0, 0.4);
	}
	if (!bClosedLoop)
	{
		const FLinearColor EndCol = FaceColors.IsEmpty() ? TrackPalette::BarrierDefaultGray : FaceColors[0];
		AppendCircuitQuadWithUV(Batch, OuterBot[0], InnerBot[0], InnerTop[0], OuterTop[0], EndCol * 0.8f, 0.0, 0.5, 0.0, 1.0);
		const int32 L = N - 1;
		AppendCircuitQuadWithUV(Batch, InnerBot[L], OuterBot[L], OuterTop[L], InnerTop[L], EndCol * 0.8f, 0.0, 0.5, 0.0, 1.0);
	}
}

void AppendCircuitWallStripUniform(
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
	float BackShade,
	float BottomShade)
{
	const int32 N = InnerBot.Num();
	if (N < 2) return;
	const int32 SegCount = bClosedLoop ? N : (N - 1);

	for (int32 I = 0; I < SegCount; ++I)
	{
		const int32 J = (I + 1) % N;
		const FLinearColor Col = bAlternateStripes
			? (((I / 2) % 2 == 0) ? StripeColorA : StripeColorB)
			: FaceColor;
		const double U0 = double(I) * 0.5;
		const double U1 = double(I + 1) * 0.5;
		AppendCircuitQuadWithUV(Batch, InnerBot[I], InnerBot[J], InnerTop[J], InnerTop[I], Col, U0, U1, 0.0, 1.0);
		AppendCircuitQuadWithUV(Batch, InnerTop[I], InnerTop[J], OuterTop[J], OuterTop[I], TopColor, U0, U1, 0.0, 0.4);
		AppendCircuitQuadWithUV(Batch, OuterTop[I], OuterTop[J], OuterBot[J], OuterBot[I], FaceColor * BackShade, U0, U1, 0.0, 1.0);
		AppendCircuitQuadWithUV(Batch, OuterBot[I], OuterBot[J], InnerBot[J], InnerBot[I], FaceColor * BottomShade, U0, U1, 0.0, 0.4);
	}
	if (!bClosedLoop)
	{
		AppendCircuitQuadWithUV(Batch, OuterBot[0], InnerBot[0], InnerTop[0], OuterTop[0], FaceColor * 0.8f, 0.0, 0.5, 0.0, 1.0);
		const int32 L = N - 1;
		AppendCircuitQuadWithUV(Batch, InnerBot[L], OuterBot[L], OuterTop[L], InnerTop[L], FaceColor * 0.8f, 0.0, 0.5, 0.0, 1.0);
	}
}

void BuildWatertightVisualTerrain(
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
	FBatch& OutNearTerrain)
{
	const int32 NX = Grid.NX;
	const int32 NY = Grid.NY;
	const int32 CellX = NX - 1;
	const int32 CellY = NY - 1;

	TArray<double> CoarseZ;
	CoarseZ.SetNumUninitialized(NX * NY);
	TArray<FColor> CoarseCols;
	CoarseCols.SetNumUninitialized(NX * NY);
	ParallelFor(NY, [&](int32 Iy)
	{
		const double Y = Grid.BoundsCm.Min.Y + double(Iy) * Grid.CellCm;
		for (int32 Ix = 0; Ix < NX; ++Ix)
		{
			const double X = Grid.BoundsCm.Min.X + double(Ix) * Grid.CellCm;
			double AbsDistCm = 1e6;
			const double Z = EvalZFn(X, Y, &AbsDistCm, nullptr);
			CoarseZ[Iy * NX + Ix] = Z;
			CoarseCols[Iy * NX + Ix] = ColorFn(Z, FMath::Min(AbsDistCm * 0.01, MaxColorDistM));
		}
	});

	OutFarTerrain.Points.Reserve(NX * NY);
	OutFarTerrain.Normals.Reserve(NX * NY);
	OutFarTerrain.Tangents.Reserve(NX * NY);
	OutFarTerrain.UVs.Reserve(NX * NY);
	OutFarTerrain.UV1.Reserve(NX * NY);
	OutFarTerrain.Colors.Reserve(NX * NY);
	OutFarTerrain.Indices.Reserve(CellX * CellY * 6);

	for (int32 Iy = 0; Iy < NY; ++Iy)
	{
		const double Y = Grid.BoundsCm.Min.Y + double(Iy) * Grid.CellCm;
		for (int32 Ix = 0; Ix < NX; ++Ix)
		{
			const double X = Grid.BoundsCm.Min.X + double(Ix) * Grid.CellCm;
			const double Z = CoarseZ[Iy * NX + Ix];
			const int32 IxL = FMath::Max(0, Ix - 1), IxR = FMath::Min(NX - 1, Ix + 1);
			const int32 IyD = FMath::Max(0, Iy - 1), IyU = FMath::Min(NY - 1, Iy + 1);
			const double DX = FMath::Max(1.0, double(IxR - IxL) * Grid.CellCm);
			const double DY = FMath::Max(1.0, double(IyU - IyD) * Grid.CellCm);
			const double DzDx = (CoarseZ[Iy * NX + IxR] - CoarseZ[Iy * NX + IxL]) / DX;
			const double DzDy = (CoarseZ[IyU * NX + Ix] - CoarseZ[IyD * NX + Ix]) / DY;
			const FVector Nrm = FVector(-DzDx, -DzDy, 1.0).GetSafeNormal();
			const FVector Tang = (FVector::ForwardVector - Nrm * (FVector::ForwardVector | Nrm)).GetSafeNormal();

			OutFarTerrain.Points.Emplace(X, Y, Z);
			OutFarTerrain.Normals.Add(Nrm);
			OutFarTerrain.Tangents.Emplace(Tang.IsNearlyZero() ? FVector::ForwardVector : Tang, false);
			OutFarTerrain.UVs.Emplace(X * 0.001, Y * 0.001);
			OutFarTerrain.UV1.Emplace(0.0, 0.0);
			OutFarTerrain.Colors.Add(CoarseCols[Iy * NX + Ix]);
		}
	}
	for (int32 Cy = 0; Cy < CellY; ++Cy)
	{
		for (int32 Cx = 0; Cx < CellX; ++Cx)
		{
			if (NearCellTier[Cy * CellX + Cx] != 0u) continue;
			const int32 I00 = Cy * NX + Cx;
			const int32 I10 = I00 + 1;
			const int32 I01 = I00 + NX;
			const int32 I11 = I01 + 1;
			OutFarTerrain.Indices.Append({I00, I11, I10, I00, I01, I11});
		}
	}

	// Emit fine NearTerrain lattice stitched linearly along every FarTerrain boundary edge.
	if (MinCx <= MaxCx && MinCy <= MaxCy)
	{
		const int32 FineW = (MaxCx - MinCx + 1) * NearSubdiv + 1;
		const int32 FineH = (MaxCy - MinCy + 1) * NearSubdiv + 1;
		const double FineStep = Grid.CellCm / double(NearSubdiv);
		const double FineMinX = Grid.BoundsCm.Min.X + double(MinCx) * Grid.CellCm;
		const double FineMinY = Grid.BoundsCm.Min.Y + double(MinCy) * Grid.CellCm;

		TArray<uint8> ActiveFine;
		ActiveFine.SetNumZeroed(FineW * FineH);
		int32 ActiveCellCount = 0;
		for (int32 Cy = MinCy; Cy <= MaxCy; ++Cy)
		{
			for (int32 Cx = MinCx; Cx <= MaxCx; ++Cx)
			{
				if (NearCellTier[Cy * CellX + Cx] == 0u) continue;
				++ActiveCellCount;
				const int32 Fx0 = (Cx - MinCx) * NearSubdiv;
				const int32 Fy0 = (Cy - MinCy) * NearSubdiv;
				for (int32 Dy = 0; Dy <= NearSubdiv; ++Dy)
					for (int32 Dx = 0; Dx <= NearSubdiv; ++Dx)
						ActiveFine[(Fy0 + Dy) * FineW + (Fx0 + Dx)] = 1u;
			}
		}

		TArray<double> FineZ;
		FineZ.SetNumZeroed(FineW * FineH);
		TArray<uint8> FineSmoothMask;
		if (BinomialSmoothPasses > 0)
		{
			FineSmoothMask.SetNumZeroed(FineW * FineH);
		}
		TArray<FColor> FineCols;
		FineCols.SetNumZeroed(FineW * FineH);
		TArray<int32> FineVertIdx;
		FineVertIdx.Init(INDEX_NONE, FineW * FineH);

		ParallelFor(FineH, [&](int32 Fy)
		{
			const double Y = FineMinY + double(Fy) * FineStep;
			for (int32 Fx = 0; Fx < FineW; ++Fx)
			{
				const int32 K = Fy * FineW + Fx;
				if (!ActiveFine[K]) continue;
				const double X = FineMinX + double(Fx) * FineStep;
				double AbsDistCm = 1e6;
				double ClearWallM = 1e4;
				const double Z = EvalZFn(X, Y, &AbsDistCm, BinomialSmoothPasses > 0 ? &ClearWallM : nullptr);
				FineZ[K] = Z;
				if (BinomialSmoothPasses > 0)
				{
					FineSmoothMask[K] = SmoothMaskFn(X, Y, AbsDistCm, ClearWallM) ? 1u : 0u;
				}
				FineCols[K] = ColorFn(Z, FMath::Min(AbsDistCm * 0.01, MaxColorDistM));
			}
		});

		if (BinomialSmoothPasses > 0)
		{
			TArray<double> FineZScratch = FineZ;
			for (int32 Pass = 0; Pass < BinomialSmoothPasses; ++Pass)
			{
				for (int32 Fy = 1; Fy < FineH - 1; ++Fy)
				{
					for (int32 Fx = 1; Fx < FineW - 1; ++Fx)
					{
						const int32 K = Fy * FineW + Fx;
						if (!FineSmoothMask[K]) continue;
						if (!ActiveFine[(Fy - 1) * FineW + (Fx - 1)] || !ActiveFine[(Fy - 1) * FineW + Fx] ||
							!ActiveFine[(Fy - 1) * FineW + (Fx + 1)] || !ActiveFine[Fy * FineW + (Fx - 1)] ||
							!ActiveFine[Fy * FineW + (Fx + 1)] || !ActiveFine[(Fy + 1) * FineW + (Fx - 1)] ||
							!ActiveFine[(Fy + 1) * FineW + Fx] || !ActiveFine[(Fy + 1) * FineW + (Fx + 1)])
						{
							continue;
						}
						const double S =
							4.0 * FineZ[K] +
							2.0 * (FineZ[K - 1] + FineZ[K + 1] + FineZ[K - FineW] + FineZ[K + FineW]) +
							1.0 * (FineZ[K - FineW - 1] + FineZ[K - FineW + 1] + FineZ[K + FineW - 1] + FineZ[K + FineW + 1]);
						FineZScratch[K] = S * (1.0 / 16.0);
					}
				}
				Swap(FineZ, FineZScratch);
			}
		}

		// Watertight linear Z-stitching along every coarse boundary edge bordering FarTerrain.
		for (int32 Cy = MinCy; Cy <= MaxCy; ++Cy)
		{
			for (int32 Cx = MinCx; Cx <= MaxCx; ++Cx)
			{
				if (NearCellTier[Cy * CellX + Cx] == 0u) continue;
				const int32 Fx0 = (Cx - MinCx) * NearSubdiv;
				const int32 Fy0 = (Cy - MinCy) * NearSubdiv;
				const double Z00 = CoarseZ[Cy * NX + Cx];
				const double Z10 = CoarseZ[Cy * NX + (Cx + 1)];
				const double Z01 = CoarseZ[(Cy + 1) * NX + Cx];
				const double Z11 = CoarseZ[(Cy + 1) * NX + (Cx + 1)];

				if (Cy == 0 || NearCellTier[(Cy - 1) * CellX + Cx] == 0u)
					for (int32 Dx = 0; Dx <= NearSubdiv; ++Dx)
						FineZ[Fy0 * FineW + (Fx0 + Dx)] = FMath::Lerp(Z00, Z10, double(Dx) / double(NearSubdiv));
				if (Cy + 1 >= CellY || NearCellTier[(Cy + 1) * CellX + Cx] == 0u)
					for (int32 Dx = 0; Dx <= NearSubdiv; ++Dx)
						FineZ[(Fy0 + NearSubdiv) * FineW + (Fx0 + Dx)] = FMath::Lerp(Z01, Z11, double(Dx) / double(NearSubdiv));
				if (Cx == 0 || NearCellTier[Cy * CellX + (Cx - 1)] == 0u)
					for (int32 Dy = 0; Dy <= NearSubdiv; ++Dy)
						FineZ[(Fy0 + Dy) * FineW + Fx0] = FMath::Lerp(Z00, Z01, double(Dy) / double(NearSubdiv));
				if (Cx + 1 >= CellX || NearCellTier[Cy * CellX + (Cx + 1)] == 0u)
					for (int32 Dy = 0; Dy <= NearSubdiv; ++Dy)
						FineZ[(Fy0 + Dy) * FineW + (Fx0 + NearSubdiv)] = FMath::Lerp(Z10, Z11, double(Dy) / double(NearSubdiv));
			}
		}

		const int32 EstVerts = ActiveCellCount * NearSubdiv * NearSubdiv;
		OutNearTerrain.Points.Reserve(EstVerts);
		OutNearTerrain.Normals.Reserve(EstVerts);
		OutNearTerrain.Tangents.Reserve(EstVerts);
		OutNearTerrain.UVs.Reserve(EstVerts);
		OutNearTerrain.UV1.Reserve(EstVerts);
		OutNearTerrain.Colors.Reserve(EstVerts);
		OutNearTerrain.Indices.Reserve(EstVerts * 6);

		for (int32 Fy = 0; Fy < FineH; ++Fy)
		{
			const double Y = FineMinY + double(Fy) * FineStep;
			for (int32 Fx = 0; Fx < FineW; ++Fx)
			{
				const int32 K = Fy * FineW + Fx;
				if (!ActiveFine[K]) continue;
				const double X = FineMinX + double(Fx) * FineStep;
				const double Z = FineZ[K];

				const int32 FxL = (Fx > 0 && ActiveFine[Fy * FineW + (Fx - 1)]) ? (Fx - 1) : Fx;
				const int32 FxR = (Fx + 1 < FineW && ActiveFine[Fy * FineW + (Fx + 1)]) ? (Fx + 1) : Fx;
				const int32 FyD = (Fy > 0 && ActiveFine[(Fy - 1) * FineW + Fx]) ? (Fy - 1) : Fy;
				const int32 FyU = (Fy + 1 < FineH && ActiveFine[(Fy + 1) * FineW + Fx]) ? (Fy + 1) : Fy;
				const double DX = FMath::Max(1.0, double(FxR - FxL) * FineStep);
				const double DY = FMath::Max(1.0, double(FyU - FyD) * FineStep);
				const double DzDx = (FxR > FxL) ? (FineZ[Fy * FineW + FxR] - FineZ[Fy * FineW + FxL]) / DX : 0.0;
				const double DzDy = (FyU > FyD) ? (FineZ[FyU * FineW + Fx] - FineZ[FyD * FineW + Fx]) / DY : 0.0;
				const FVector Nrm = FVector(-DzDx, -DzDy, 1.0).GetSafeNormal();
				const FVector Tang = (FVector::ForwardVector - Nrm * (FVector::ForwardVector | Nrm)).GetSafeNormal();

				const int32 VIdx = OutNearTerrain.Points.Emplace(X, Y, Z);
				OutNearTerrain.Normals.Add(Nrm);
				OutNearTerrain.Tangents.Emplace(Tang.IsNearlyZero() ? FVector::ForwardVector : Tang, false);
				OutNearTerrain.UVs.Emplace(X * 0.001, Y * 0.001);
				OutNearTerrain.UV1.Emplace(0.0, 0.0);
				OutNearTerrain.Colors.Add(FineCols[K]);
				FineVertIdx[K] = VIdx;
			}
		}

		for (int32 Cy = MinCy; Cy <= MaxCy; ++Cy)
		{
			for (int32 Cx = MinCx; Cx <= MaxCx; ++Cx)
			{
				if (NearCellTier[Cy * CellX + Cx] == 0u) continue;
				const int32 Fx0 = (Cx - MinCx) * NearSubdiv;
				const int32 Fy0 = (Cy - MinCy) * NearSubdiv;
				for (int32 Dy = 0; Dy < NearSubdiv; ++Dy)
				{
					for (int32 Dx = 0; Dx < NearSubdiv; ++Dx)
					{
						const int32 I00 = FineVertIdx[(Fy0 + Dy) * FineW + (Fx0 + Dx)];
						const int32 I10 = FineVertIdx[(Fy0 + Dy) * FineW + (Fx0 + Dx + 1)];
						const int32 I01 = FineVertIdx[(Fy0 + Dy + 1) * FineW + (Fx0 + Dx)];
						const int32 I11 = FineVertIdx[(Fy0 + Dy + 1) * FineW + (Fx0 + Dx + 1)];
						if (I00 != INDEX_NONE && I10 != INDEX_NONE && I01 != INDEX_NONE && I11 != INDEX_NONE)
						{
							OutNearTerrain.Indices.Append({I00, I11, I10, I00, I01, I11});
						}
					}
				}
			}
		}
	}
}

void BuildTwoTierTerrainCollision(
	const FElevationFallbackGrid& Grid,
	const TArray<uint8>& NearCellTier,
	int32 CoarseStep,
	int32 HighResSubdiv,
	int32 HighResReserveHint,
	TFunctionRef<double(double X, double Y)> EvalZFn,
	FBatch& OutTerrainCollision)
{
	const int32 NX = Grid.NX;
	const int32 NY = Grid.NY;
	const int32 CellX = NX - 1;
	const int32 CellY = NY - 1;
	const int32 GX = (NX - 1) / CoarseStep + 1;
	const int32 GY = (NY - 1) / CoarseStep + 1;
	const int32 Stride = HighResSubdiv + 1;
	const int32 VertsPerCell = Stride * Stride;

	TArray<double> FarZ;
	FarZ.SetNumUninitialized(GX * GY);
	ParallelFor(GY, [&](int32 Jy)
	{
		const int32 Sy = FMath::Min(Jy * CoarseStep, NY - 1);
		const double Y = Grid.BoundsCm.Min.Y + double(Sy) * Grid.CellCm;
		for (int32 Jx = 0; Jx < GX; ++Jx)
		{
			const int32 Sx = FMath::Min(Jx * CoarseStep, NX - 1);
			const double X = Grid.BoundsCm.Min.X + double(Sx) * Grid.CellCm;
			FarZ[Jy * GX + Jx] = EvalZFn(X, Y);
		}
	});

	struct FHighResCell
	{
		int32 Jx = 0;
		int32 Jy = 0;
		double X0 = 0.0, Y0 = 0.0, X1 = 0.0, Y1 = 0.0;
	};
	TArray<FHighResCell> HighResCells;
	HighResCells.Reserve(HighResReserveHint);
	for (int32 Jy = 0; Jy < GY - 1; ++Jy)
	{
		const int32 Cy0 = FMath::Min(Jy * CoarseStep, CellY - 1);
		const int32 Cy1 = FMath::Min(Cy0 + 1, CellY - 1);
		for (int32 Jx = 0; Jx < GX - 1; ++Jx)
		{
			const int32 Cx0 = FMath::Min(Jx * CoarseStep, CellX - 1);
			const int32 Cx1 = FMath::Min(Cx0 + 1, CellX - 1);
			const bool bHighRes =
				(NearCellTier[Cy0 * CellX + Cx0] == 2u) || (NearCellTier[Cy0 * CellX + Cx1] == 2u) ||
				(NearCellTier[Cy1 * CellX + Cx0] == 2u) || (NearCellTier[Cy1 * CellX + Cx1] == 2u);
			if (bHighRes)
			{
				FHighResCell& C = HighResCells.AddDefaulted_GetRef();
				C.Jx = Jx;
				C.Jy = Jy;
				C.X0 = Grid.BoundsCm.Min.X + double(Cx0) * Grid.CellCm;
				C.Y0 = Grid.BoundsCm.Min.Y + double(Cy0) * Grid.CellCm;
				C.X1 = Grid.BoundsCm.Min.X + double(FMath::Min(Cx0 + CoarseStep, NX - 1)) * Grid.CellCm;
				C.Y1 = Grid.BoundsCm.Min.Y + double(FMath::Min(Cy0 + CoarseStep, NY - 1)) * Grid.CellCm;
			}
		}
	}

	TArray<double> AllSubZ;
	AllSubZ.SetNumUninitialized(HighResCells.Num() * VertsPerCell);
	ParallelFor(HighResCells.Num(), [&](int32 Idx)
	{
		const FHighResCell& C = HighResCells[Idx];
		double* CellSubZ = AllSubZ.GetData() + Idx * VertsPerCell;
		for (int32 Sy = 0; Sy <= HighResSubdiv; ++Sy)
		{
			const double Py = FMath::Lerp(C.Y0, C.Y1, double(Sy) / double(HighResSubdiv));
			for (int32 Sx = 0; Sx <= HighResSubdiv; ++Sx)
			{
				const double Px = FMath::Lerp(C.X0, C.X1, double(Sx) / double(HighResSubdiv));
				CellSubZ[Sy * Stride + Sx] = EvalZFn(Px, Py);
			}
		}
	});

	TArray<int32> FarIdx;
	FarIdx.SetNumUninitialized(GX * GY);

	const int32 EstPts = GX * GY + HighResCells.Num() * VertsPerCell;
	OutTerrainCollision.Points.Reserve(EstPts);
	OutTerrainCollision.Normals.Reserve(EstPts);
	OutTerrainCollision.Tangents.Reserve(EstPts);
	OutTerrainCollision.UVs.Reserve(EstPts);
	OutTerrainCollision.UV1.Reserve(EstPts);
	OutTerrainCollision.Colors.Reserve(EstPts);

	for (int32 Jy = 0; Jy < GY; ++Jy)
	{
		const int32 Sy = FMath::Min(Jy * CoarseStep, NY - 1);
		const double Y = Grid.BoundsCm.Min.Y + double(Sy) * Grid.CellCm;
		for (int32 Jx = 0; Jx < GX; ++Jx)
		{
			const int32 Sx = FMath::Min(Jx * CoarseStep, NX - 1);
			const double X = Grid.BoundsCm.Min.X + double(Sx) * Grid.CellCm;
			const int32 VIdx = OutTerrainCollision.Points.Emplace(X, Y, FarZ[Jy * GX + Jx]);
			OutTerrainCollision.Normals.Add(FVector::UpVector);
			OutTerrainCollision.Tangents.Emplace(FVector::ForwardVector, false);
			OutTerrainCollision.UVs.Emplace(X * 0.001, Y * 0.001);
			OutTerrainCollision.UV1.Emplace(0.0, 0.0);
			OutTerrainCollision.Colors.Add(FColor::White);
			FarIdx[Jy * GX + Jx] = VIdx;
		}
	}

	int32 HighResCursor = 0;
	for (int32 Jy = 0; Jy < GY - 1; ++Jy)
	{
		for (int32 Jx = 0; Jx < GX - 1; ++Jx)
		{
			const bool bHighRes = (HighResCursor < HighResCells.Num())
				&& (HighResCells[HighResCursor].Jx == Jx)
				&& (HighResCells[HighResCursor].Jy == Jy);
			if (!bHighRes)
			{
				const int32 I00 = FarIdx[Jy * GX + Jx];
				const int32 I10 = FarIdx[Jy * GX + (Jx + 1)];
				const int32 I01 = FarIdx[(Jy + 1) * GX + Jx];
				const int32 I11 = FarIdx[(Jy + 1) * GX + (Jx + 1)];
				OutTerrainCollision.Indices.Append({I00, I11, I10, I00, I01, I11});
			}
			else
			{
				const int32 CellIdx = HighResCursor++;
				const FHighResCell& C = HighResCells[CellIdx];
				const double* CellSubZ = AllSubZ.GetData() + CellIdx * VertsPerCell;
				const int32 Base = OutTerrainCollision.Points.Num();
				for (int32 Sy = 0; Sy <= HighResSubdiv; ++Sy)
				{
					const double Py = FMath::Lerp(C.Y0, C.Y1, double(Sy) / double(HighResSubdiv));
					for (int32 Sx = 0; Sx <= HighResSubdiv; ++Sx)
					{
						const double Px = FMath::Lerp(C.X0, C.X1, double(Sx) / double(HighResSubdiv));
						OutTerrainCollision.Points.Emplace(Px, Py, CellSubZ[Sy * Stride + Sx]);
						OutTerrainCollision.Normals.Add(FVector::UpVector);
						OutTerrainCollision.Tangents.Emplace(FVector::ForwardVector, false);
						OutTerrainCollision.UVs.Emplace(Px * 0.001, Py * 0.001);
						OutTerrainCollision.UV1.Emplace(0.0, 0.0);
						OutTerrainCollision.Colors.Add(FColor::White);
					}
				}
				for (int32 Sy = 0; Sy < HighResSubdiv; ++Sy)
				{
					for (int32 Sx = 0; Sx < HighResSubdiv; ++Sx)
					{
						const int32 A = Base + Sy * Stride + Sx;
						const int32 B = A + 1;
						const int32 CIdx = A + Stride + 1;
						const int32 D = A + Stride;
						OutTerrainCollision.Indices.Append({A, CIdx, B, A, D, CIdx});
					}
				}
			}
		}
	}
}

bool LoadCircuitNaniteAssets(
	ATourTrack& Track,
	UProceduralMeshComponent* VisualRoot,
	UProceduralMeshComponent* TerrainRoot,
	const TCHAR* ManifestRelDir,
	const TCHAR* AssetPackageRoot,
	const TCHAR* LogCircuitName,
	FCircuitNaniteLoadResult& OutResult)
{
	OutResult = FCircuitNaniteLoadResult{};
	const TCHAR* CircuitTag = LogCircuitName ? LogCircuitName : TEXT("Circuit");
	const FString ManifestPath = FPaths::ProjectContentDir() / ManifestRelDir / TEXT("VenueNanite.manifest");
	FString Text;
	if (!FFileHelper::LoadFileToString(Text, *ManifestPath))
	{
		return false;
	}

	TArray<FString> Lines;
	Text.ParseIntoArrayLines(Lines, true);
	int32 LoadedCount = 0;
	for (const FString& RawLine : Lines)
	{
		const FString Line = RawLine.TrimStartAndEnd();
		if (Line.IsEmpty() || Line.StartsWith(TEXT("#")) || Line.StartsWith(TEXT("VERSION")))
		{
			continue;
		}

		TArray<FString> Parts;
		Line.ParseIntoArrayWS(Parts);
		if (Parts.Num() < 6)
		{
			continue;
		}

		const FString& Category = Parts[0];
		const FString& AssetName = Parts[1];
		const FVector Origin(FCString::Atod(*Parts[2]), FCString::Atod(*Parts[3]), FCString::Atod(*Parts[4]));
		const FString AssetPath = FString::Printf(TEXT("%s/%s.%s"), AssetPackageRoot, *AssetName, *AssetName);
		UStaticMesh* Mesh = LoadObject<UStaticMesh>(nullptr, *AssetPath);
		if (!Mesh)
		{
			UE_LOG(LogTemp, Warning, TEXT("Load%sNaniteAssets: Missing cooked Nanite asset %s"), CircuitTag, *AssetPath);
			continue;
		}

		const bool bIsNearTerrain = (Category == TEXT("NearTerrain"));
		const bool bIsTerrain = (Category == TEXT("Terrain")) || bIsNearTerrain;
		const int32 EntryTris = FCString::Atoi(*Parts[5]);
		USceneComponent* ParentComp = bIsTerrain ? static_cast<USceneComponent*>(TerrainRoot)
		                                         : static_cast<USceneComponent*>(VisualRoot);
		UStaticMeshComponent* Comp = NewObject<UStaticMeshComponent>(&Track, FName(*AssetName));
		Comp->SetMobility(EComponentMobility::Static);
		Comp->SetupAttachment(ParentComp);
		Comp->SetRelativeLocation(Origin);
		Comp->SetStaticMesh(Mesh);
		Comp->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Comp->SetGenerateOverlapEvents(false);
		Comp->SetCanEverAffectNavigation(false);
		Comp->SetCastShadow(!bIsTerrain);
		Comp->bAffectDistanceFieldLighting = !bIsTerrain;
		Comp->bVisibleInRayTracing = !bIsTerrain;
		Comp->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
		Comp->RegisterComponent();

		if (Category == TEXT("Guardrail"))
		{
			OutResult.bLoadedGuardrails = true;
			++OutResult.GuardrailTileCount;
			OutResult.GuardrailComponents.Add(Comp);
		}
		else if (Category == TEXT("TyreWall"))
		{
			OutResult.bLoadedTyreWalls = true;
			++OutResult.TyreWallTileCount;
			OutResult.TyreWallComponents.Add(Comp);
		}
		else if (Category == TEXT("Structure"))
		{
			OutResult.bLoadedStructures = true;
			++OutResult.StructureTileCount;
			OutResult.StructureComponents.Add(Comp);
		}
		else if (bIsNearTerrain)
		{
			OutResult.bLoadedNearTerrain = true;
			++OutResult.NearTerrainTileCount;
			OutResult.NearTerrainTriCount += EntryTris;
			OutResult.NearTerrainComponents.Add(Comp);
		}
		else if (bIsTerrain)
		{
			OutResult.bLoadedTerrain = true;
			++OutResult.TerrainTileCount;
			OutResult.TerrainComponents.Add(Comp);
		}
		++LoadedCount;
	}

	UE_LOG(LogTemp, Display,
		TEXT("TOUR %s Nanite loaded=%d (guardrail=%d tyre=%d struct=%d farTerrain=%d nearTerrain=%d[%d tris])"),
		CircuitTag, LoadedCount, OutResult.GuardrailTileCount, OutResult.TyreWallTileCount,
		OutResult.StructureTileCount, OutResult.TerrainTileCount,
		OutResult.NearTerrainTileCount, OutResult.NearTerrainTriCount);
	return LoadedCount > 0;
}

bool EvalSpaGravelSplitCm(
	double HalfWidthCm,
	double WallDistCm,
	bool bZoneHasGravel,
	double& OutInnerEdgeCm,
	double& OutGravelEdgeCm,
	double& OutWallSpanCm)
{
	OutInnerEdgeCm = HalfWidthCm + 207.0;
	const double OuterLatCm = WallDistCm + 42.0; // Matches SpaCircuitBuilder 42 cm tuck under Armco wall
	OutWallSpanCm = FMath::Max(0.0, OuterLatCm - OutInnerEdgeCm);
	if (!bZoneHasGravel || OutWallSpanCm <= 800.0)
	{
		OutGravelEdgeCm = OuterLatCm;
		return false;
	}
	OutGravelEdgeCm = OutInnerEdgeCm + OutWallSpanCm * 0.42;
	return true;
}

bool EvalMonzaGravelSplitCm(
	double HalfWidthCm,
	double WallDistCm,
	bool bDeepGravel,
	double MinPavedMarginCm,
	double& OutInnerEdgeCm,
	double& OutGravelEdgeCm,
	double& OutWallSpanCm)
{
	OutInnerEdgeCm = HalfWidthCm + 207.0;
	const double OuterLatCm = WallDistCm + 40.0; // Matches MonzaCircuitBuilder 40 cm tuck under Armco wall
	OutWallSpanCm = FMath::Max(0.0, OuterLatCm - OutInnerEdgeCm);
	if (OutWallSpanCm <= 650.0)
	{
		OutGravelEdgeCm = OuterLatCm;
		return false;
	}
	const double TargetFrac = bDeepGravel ? 0.32 : 0.42;
	const double ApronFrac = FMath::Clamp(FMath::Max(TargetFrac, MinPavedMarginCm / OutWallSpanCm), 0.25, 0.62);
	OutGravelEdgeCm = OutInnerEdgeCm + OutWallSpanCm * ApronFrac;
	return true;
}

void EvalCrossoverSoffitSpanM(
	double UnderpassCenterM,
	double CrossingAngleDeg,
	double OverpassSoffitHalfWidthCm,
	double UnderpassLateralCm,
	double EndMarginCm,
	double& OutMinM,
	double& OutMaxM)
{
	const double AngleRad = FMath::DegreesToRadians(FMath::Clamp(CrossingAngleDeg, 15.0, 165.0));
	const double SinA = FMath::Max(0.25, FMath::Sin(AngleRad));
	const double CosA = FMath::Cos(AngleRad);
	// Skewed bridge soffit projects along underpass centerline as +/- (HalfW / sin(a)),
	// shifted longitudinally by Lateral / tan(a) at signed offset UnderpassLateralCm.
	const double CenterShiftM = (UnderpassLateralCm * (CosA / SinA)) * 0.01;
	const double HalfSpanM = FMath::Max(0.0, ((OverpassSoffitHalfWidthCm / SinA) - EndMarginCm) * 0.01);
	OutMinM = UnderpassCenterM + CenterShiftM - HalfSpanM;
	OutMaxM = UnderpassCenterM + CenterShiftM + HalfSpanM;
}

void AppendCircuitWeatheringQuad(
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
	float Alpha)
{
	FLinearColor Col = Tint;
	Col.A = FMath::Clamp(Alpha, 0.0f, 1.0f);
	const int32 Base = Batch.Points.Num();
	Batch.Quad(P0, P1, P2, P3, Col);
	const uint8 AlphaByte = uint8(FMath::Clamp(FMath::RoundToInt(Col.A * 255.0f), 0, 255));
	for (int32 K = 0; K < 4; ++K)
	{
		Batch.Colors[Base + K].A = AlphaByte;
	}
	Batch.UVs.Emplace(U0, V0);
	Batch.UVs.Emplace(U1, V0);
	Batch.UVs.Emplace(U1, V1);
	Batch.UVs.Emplace(U0, V1);
	for (int32 K = 0; K < 4; ++K)
	{
		Batch.UV1.Emplace(TypeId, Param);
	}
}

void BuildHorizonTerrainSkirt(
	const FElevationFallbackGrid& Grid,
	const FHorizonTerrainSkirtConfig& Config,
	FBatch& OutSkirt)
{
	if (!Grid.IsValid() || Config.RadialRings < 2)
	{
		return;
	}

	// Collect closed CCW perimeter loop of TerrainFallback.bin border vertices so ring 0
	// matches the exact fallback grid perimeter XY & Z height with zero seam or crack.
	TArray<FVector> Perimeter;
	const int32 PerimCount = 2 * ((Grid.NX - 1) + (Grid.NY - 1));
	Perimeter.Reserve(PerimCount);

	auto GridPt = [&](int32 Ix, int32 Iy) -> FVector
	{
		const double X = Grid.BoundsCm.Min.X + double(Ix) * Grid.CellCm;
		const double Y = Grid.BoundsCm.Min.Y + double(Iy) * Grid.CellCm;
		const double Z = double(Grid.HeightsCm[Iy * Grid.NX + Ix]);
		return FVector(X, Y, Z);
	};

	for (int32 Ix = 0; Ix < Grid.NX - 1; ++Ix)          Perimeter.Add(GridPt(Ix, 0));
	for (int32 Iy = 0; Iy < Grid.NY - 1; ++Iy)          Perimeter.Add(GridPt(Grid.NX - 1, Iy));
	for (int32 Ix = Grid.NX - 1; Ix > 0; --Ix)          Perimeter.Add(GridPt(Ix, Grid.NY - 1));
	for (int32 Iy = Grid.NY - 1; Iy > 0; --Iy)          Perimeter.Add(GridPt(0, Iy));

	const int32 N = Perimeter.Num();
	if (N < 4) return;

	const FVector2D Center = Grid.BoundsCm.GetCenter();
	const double HalfExtent = FMath::Max(Config.OuterHalfExtentCm, Grid.BoundsCm.GetExtent().GetMax() + 100000.0);
	const int32 Rings = Config.RadialRings;

	// Compute outer target XY on +/-HalfExtent square by radial projection from grid center.
	TArray<FVector2D> OuterXY;
	OuterXY.SetNumUninitialized(N);
	for (int32 I = 0; I < N; ++I)
	{
		const double Dx = Perimeter[I].X - Center.X;
		const double Dy = Perimeter[I].Y - Center.Y;
		const double MaxAbs = FMath::Max(1.0, FMath::Max(FMath::Abs(Dx), FMath::Abs(Dy)));
		const double Scale = HalfExtent / MaxAbs;
		OuterXY[I] = FVector2D(Center.X + Dx * Scale, Center.Y + Dy * Scale);
	}

	// Precompute smooth non-linear ring fractions (dense near perimeter, stretching smoothly to +/-4.5 km).
	TArray<double> RingFrac;
	RingFrac.SetNumUninitialized(Rings + 1);
	for (int32 R = 0; R <= Rings; ++R)
	{
		const double U = double(R) / double(Rings);
		RingFrac[R] = FMath::Pow(U, 1.85);
	}

	auto EvalOuterZ = [&](int32 PerimIdx, double T) -> double
	{
		const FVector& P0 = Perimeter[PerimIdx];
		if (T <= 1e-6) return P0.Z;

		const double X = FMath::Lerp(P0.X, OuterXY[PerimIdx].X, T);
		const double Y = FMath::Lerp(P0.Y, OuterXY[PerimIdx].Y, T);
		const double DirX = FMath::Clamp((X - Center.X) / HalfExtent, -1.0, 1.0);
		const double DirY = FMath::Clamp((Y - Center.Y) / HalfExtent, -1.0, 1.0);

		const double SlopeBias =
			FMath::Max(0.0, DirX) * Config.EastSlopeCm +
			FMath::Max(0.0, -DirX) * Config.WestSlopeCm +
			FMath::Max(0.0, DirY) * Config.NorthSlopeCm +
			FMath::Max(0.0, -DirY) * Config.SouthSlopeCm;

		const double XKm = X * 1e-5;
		const double YKm = Y * 1e-5;
		const double Wave =
			0.55 * FMath::Sin(XKm * 1.45 + 0.60 * YKm) * FMath::Cos(YKm * 1.20 - 0.35 * XKm) +
			0.30 * FMath::Sin(XKm * 2.85 - YKm * 2.15 + 1.1) +
			0.15 * FMath::Cos(XKm * 4.40 + YKm * 3.70 - 0.7);
		// Smooth C1 ramp-in from 0 at perimeter so slope transitions gently with zero ridge lip.
		const double Env = T * T * (3.0 - 2.0 * T);
		return P0.Z + Env * (SlopeBias + Config.RidgeAmpCm * (0.35 + 0.65 * Wave));
	};

	const FColor SkirtCol = Config.OuterColor.ToFColor(true);
	OutSkirt.Points.Reserve(OutSkirt.Points.Num() + (Rings + 1) * N);
	OutSkirt.Normals.Reserve(OutSkirt.Normals.Num() + (Rings + 1) * N);
	OutSkirt.Tangents.Reserve(OutSkirt.Tangents.Num() + (Rings + 1) * N);
	OutSkirt.UVs.Reserve(OutSkirt.UVs.Num() + (Rings + 1) * N);
	OutSkirt.Colors.Reserve(OutSkirt.Colors.Num() + (Rings + 1) * N);
	OutSkirt.Indices.Reserve(OutSkirt.Indices.Num() + Rings * N * 6);

	const int32 BaseVertex = OutSkirt.Points.Num();
	for (int32 R = 0; R <= Rings; ++R)
	{
		const double T = RingFrac[R];
		for (int32 I = 0; I < N; ++I)
		{
			const double X = FMath::Lerp(Perimeter[I].X, OuterXY[I].X, T);
			const double Y = FMath::Lerp(Perimeter[I].Y, OuterXY[I].Y, T);
			const double Z = EvalOuterZ(I, T);
			OutSkirt.Points.Emplace(X, Y, Z);
			OutSkirt.Normals.Add(FVector::UpVector);
			OutSkirt.Tangents.Emplace(FVector(1.0, 0.0, 0.0), false);
			OutSkirt.UVs.Emplace(X * 0.01, Y * 0.01);
			OutSkirt.Colors.Add(SkirtCol);
		}
	}

	// Accumulate smooth per-vertex upward normals (+Z) from actual sloped horizon terrain triangles
	for (int32 R = 0; R < Rings; ++R)
	{
		const int32 Row0 = BaseVertex + R * N;
		const int32 Row1 = BaseVertex + (R + 1) * N;
		for (int32 I = 0; I < N; ++I)
		{
			const int32 Inext = (I + 1) % N;
			const int32 A = Row0 + I;
			const int32 B = Row0 + Inext;
			const int32 C = Row1 + Inext;
			const int32 D = Row1 + I;
			// UE left-handed front-facing upward (+Z) winding requires ((B-A) ^ (C-A)).Z <= 0.0
			// (matching FBatch::Quad normal N = (D-A) ^ (B-A) = +Z).
			const FVector Cross = (OutSkirt.Points[B] - OutSkirt.Points[A]) ^ (OutSkirt.Points[C] - OutSkirt.Points[A]);
			if (Cross.Z <= 0.0)
			{
				OutSkirt.Indices.Add(A); OutSkirt.Indices.Add(B); OutSkirt.Indices.Add(C);
				OutSkirt.Indices.Add(A); OutSkirt.Indices.Add(C); OutSkirt.Indices.Add(D);
			}
			else
			{
				OutSkirt.Indices.Add(A); OutSkirt.Indices.Add(C); OutSkirt.Indices.Add(B);
				OutSkirt.Indices.Add(A); OutSkirt.Indices.Add(D); OutSkirt.Indices.Add(C);
			}
			const FVector TriN = (Cross.Z <= 0.0 ? -Cross : Cross).GetSafeNormal();
			if (TriN.Z > 0.1)
			{
				OutSkirt.Normals[A] += TriN;
				OutSkirt.Normals[B] += TriN;
				OutSkirt.Normals[C] += TriN;
				OutSkirt.Normals[D] += TriN;
			}
		}
	}
	for (int32 V = BaseVertex; V < OutSkirt.Normals.Num(); ++V)
	{
		OutSkirt.Normals[V] = OutSkirt.Normals[V].GetSafeNormal();
	}
}

void BuildBatchEdgeTransitionSkirts(
	const FBatch& SourceBatch,
	bool bIsGravel,
	const FCircuitGroundMask& Mask,
	TFunctionRef<double(double X, double Y)> EvalTerrainZCm,
	FBatch& OutSkirt)
{
	if (SourceBatch.Points.IsEmpty() || SourceBatch.Indices.Num() < 3 || !Mask.bBuilt)
	{
		return;
	}

	// Quantize XY to 2 cm grid so duplicate split vertices along seams share identical edge keys.
	auto QuantKey = [](const FVector& P) -> uint64
	{
		const int32 Qx = FMath::RoundToInt(P.X * 0.5);
		const int32 Qy = FMath::RoundToInt(P.Y * 0.5);
		return (uint64(uint32(Qx)) << 32) | uint64(uint32(Qy));
	};

	struct FEdgeRec
	{
		FVector A;
		FVector B;
		FVector Opp;
		int32 Count = 0;
	};
	TMap<TPair<uint64, uint64>, FEdgeRec> EdgeMap;
	EdgeMap.Reserve(SourceBatch.Indices.Num());

	const auto& Verts = SourceBatch.Points;
	const auto& Idx = SourceBatch.Indices;
	for (int32 T = 0; T + 2 < Idx.Num(); T += 3)
	{
		const FVector P[3] = { Verts[Idx[T]], Verts[Idx[T + 1]], Verts[Idx[T + 2]] };
		const uint64 K[3] = { QuantKey(P[0]), QuantKey(P[1]), QuantKey(P[2]) };
		for (int32 E = 0; E < 3; ++E)
		{
			const int32 E1 = (E + 1) % 3;
			const int32 E2 = (E + 2) % 3;
			if (K[E] == K[E1]) continue;
			const TPair<uint64, uint64> Key = (K[E] < K[E1])
				? TPair<uint64, uint64>(K[E], K[E1])
				: TPair<uint64, uint64>(K[E1], K[E]);
			FEdgeRec& Rec = EdgeMap.FindOrAdd(Key);
			if (Rec.Count == 0)
			{
				Rec.A = P[E];
				Rec.B = P[E1];
				Rec.Opp = P[E2];
			}
			++Rec.Count;
		}
	}

	const FColor InnerCol(255, 255, 255, 255);
	const FColor OuterCol(255, 255, 255, 0);
	const FVector2D TypeUV1(bIsGravel ? 1.0 : 0.0, 0.0);

	for (const auto& Pair : EdgeMap)
	{
		const FEdgeRec& E = Pair.Value;
		if (E.Count != 1) continue; // internal shared edge

		const FVector2D Dir2D(E.B.X - E.A.X, E.B.Y - E.A.Y);
		const double Len = Dir2D.Size();
		if (Len < 8.0 || Len > 1200.0) continue;

		FVector2D OutN(Dir2D.Y / Len, -Dir2D.X / Len);
		const FVector2D ToOpp(E.Opp.X - E.A.X, E.Opp.Y - E.A.Y);
		if (FVector2D::DotProduct(OutN, ToOpp) > 0.0)
		{
			OutN = -OutN;
		}

		const FVector2D Mid2D(0.5 * (E.A.X + E.B.X), 0.5 * (E.A.Y + E.B.Y));
		const FVector2D Probe = Mid2D + OutN * 52.0;
		if (Mask.SampleFlags(Probe.X, Probe.Y) != 0u) continue; // only feather into open grass

		// Organic 42..55 cm skirt width from deterministic spatial Perlin noise.
		const double WidthA = 48.0 + 7.0 * FMath::PerlinNoise2D(FVector2D(E.A.X, E.A.Y) * 0.0025);
		const double WidthB = 48.0 + 7.0 * FMath::PerlinNoise2D(FVector2D(E.B.X, E.B.Y) * 0.0025);

		const FVector2D InA2 = FVector2D(E.A.X, E.A.Y) - OutN * 8.0;
		const FVector2D InB2 = FVector2D(E.B.X, E.B.Y) - OutN * 8.0;
		const FVector2D OutA2 = FVector2D(E.A.X, E.A.Y) + OutN * WidthA;
		const FVector2D OutB2 = FVector2D(E.B.X, E.B.Y) + OutN * WidthB;

		const FVector IA(InA2.X, InA2.Y, E.A.Z + 0.25);
		const FVector IB(InB2.X, InB2.Y, E.B.Z + 0.25);
		const FVector OA(OutA2.X, OutA2.Y, EvalTerrainZCm(OutA2.X, OutA2.Y) + 0.25);
		const FVector OB(OutB2.X, OutB2.Y, EvalTerrainZCm(OutB2.X, OutB2.Y) + 0.25);

		const FVector Cross = (IB - IA) ^ (OB - IA);
		const int32 Base = OutSkirt.Points.Num();
		// UE left-handed front-facing upward (+Z) winding requires ((B-A) ^ (C-A)).Z <= 0.0
		if (Cross.Z <= 0.0)
		{
			OutSkirt.Quad(IA, IB, OB, OA, InnerCol);
			OutSkirt.Colors[Base + 2] = OuterCol;
			OutSkirt.Colors[Base + 3] = OuterCol;
		}
		else
		{
			OutSkirt.Quad(IA, OA, OB, IB, InnerCol);
			OutSkirt.Colors[Base + 1] = OuterCol;
			OutSkirt.Colors[Base + 2] = OuterCol;
		}
		for (int32 V = 0; V < 4; ++V)
		{
			const FVector& P = OutSkirt.Points[Base + V];
			OutSkirt.UVs.Emplace(P.X * 0.01, P.Y * 0.01);
			OutSkirt.UV1.Add(TypeUV1);
		}
	}
}
} // namespace TourCircuit
