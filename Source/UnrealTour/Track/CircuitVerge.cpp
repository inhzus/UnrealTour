#include "CircuitVerge.h"
#include "CircuitElevation.h"
#include "CircuitScenery.h"
#include "TourTrackCache.h"
#include "Async/ParallelFor.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/Texture2D.h"
#include "TextureResource.h"

namespace TourCircuit
{
namespace
{
// 3-4 Euclidean Chamfer distance stored in 1/3-cell units (max 60 m = 180 <= 255).
constexpr uint8 MaxDistThirds = 180u;

double Hash21(int32 X, int32 Y, uint32 Seed)
{
    uint32 H = uint32(X) * 374761393u + uint32(Y) * 668265263u + Seed * 2246822519u;
    H = (H ^ (H >> 13)) * 1274126177u;
    return double((H ^ (H >> 16)) & 0xFFFFFFu) / 16777215.0;
}

void ComputeDistanceField(const TArray<uint8>& Flags, uint8 TargetMask, bool bZeroIsTarget, TArray<uint8>& OutDist)
{
    const int32 NX = FVenueGroundMask::NX;
    const int32 NY = FVenueGroundMask::NY;
    OutDist.SetNumUninitialized(NX * NY);
    for (int32 I = 0; I < NX * NY; ++I)
    {
        const bool bHit = bZeroIsTarget ? (Flags[I] == 0u) : ((Flags[I] & TargetMask) != 0u);
        OutDist[I] = bHit ? 0u : MaxDistThirds;
    }
    // Forward pass (bottom-left to top-right) with 3-4 isotropic Euclidean Chamfer weights.
    for (int32 Iy = 0; Iy < NY; ++Iy)
    {
        const int32 Row = Iy * NX;
        for (int32 Ix = 0; Ix < NX; ++Ix)
        {
            uint8 D = OutDist[Row + Ix];
            if (D == 0u) continue;
            if (Ix > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MaxDistThirds, OutDist[Row + Ix - 1] + 3)));
            if (Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MaxDistThirds, OutDist[Row - NX + Ix] + 3)));
            if (Ix > 0 && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MaxDistThirds, OutDist[Row - NX + Ix - 1] + 4)));
            if (Ix + 1 < NX && Iy > 0) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MaxDistThirds, OutDist[Row - NX + Ix + 1] + 4)));
            OutDist[Row + Ix] = D;
        }
    }
    // Backward pass (top-right to bottom-left).
    for (int32 Iy = NY - 1; Iy >= 0; --Iy)
    {
        const int32 Row = Iy * NX;
        for (int32 Ix = NX - 1; Ix >= 0; --Ix)
        {
            uint8 D = OutDist[Row + Ix];
            if (D == 0u) continue;
            if (Ix + 1 < NX) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MaxDistThirds, OutDist[Row + Ix + 1] + 3)));
            if (Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MaxDistThirds, OutDist[Row + NX + Ix] + 3)));
            if (Ix + 1 < NX && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MaxDistThirds, OutDist[Row + NX + Ix + 1] + 4)));
            if (Ix > 0 && Iy + 1 < NY) D = FMath::Min<uint8>(D, uint8(FMath::Min<int32>(MaxDistThirds, OutDist[Row + NX + Ix - 1] + 4)));
            OutDist[Row + Ix] = D;
        }
    }
}

float SampleBilinearM(const TArray<uint8>& Field, double Gx, double Gy)
{
    const int32 NX = FVenueGroundMask::NX;
    const int32 NY = FVenueGroundMask::NY;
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
    return float((Top + (Bot - Top) * Fy) * FVenueGroundMask::DistUnitM);
}

uint8 ClassifyMaskFlagForVenueLayer(int32 LayerId)
{
    switch (LayerId)
    {
    case 44: case 52: case 55: case 56:
        return FVenueGroundMask::FlagPaved;
    case 32: case 59:
        return FVenueGroundMask::FlagGravel;
    case 0: case 1: case 2: case 3: case 7: case 8: case 9:
    case 13: case 14: case 16: case 17: case 18: case 19: case 23:
    case 31: case 33: case 34: case 35: case 36: case 38: case 39:
    case 40: case 41: case 42: case 46: case 48: case 49: case 50:
    case 67: case 68:
        return FVenueGroundMask::FlagStructure;
    default:
        return 0u;
    }
}
}

void FVenueGroundMask::Initialize()
{
    Flags.Init(0u, NX * NY);
    bBuilt = false;
}

bool FVenueGroundMask::WorldToGrid(double X, double Y, int32& OutIx, int32& OutIy) const
{
    OutIx = FMath::FloorToInt((X - MinX) / CellCm);
    OutIy = FMath::FloorToInt((Y - MinY) / CellCm);
    return OutIx >= 0 && OutIx < NX && OutIy >= 0 && OutIy < NY;
}

void FVenueGroundMask::MarkTriangle(const FVector& A, const FVector& B, const FVector& C, uint8 Flag)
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
        // Thin/vertical barrier triangle: mark its 2D bounding cells directly.
        for (int32 Iy = Iy0; Iy <= Iy1; ++Iy)
            for (int32 Ix = Ix0; Ix <= Ix1; ++Ix)
                Flags[Iy * NX + Ix] |= Flag;
        return;
    }
    const double Sign = Area2 > 0.0 ? 1.0 : -1.0;
    // Tight 0.15-cell pad keeps narrow 2.5-3.5 m trackside grass ribbons open for 3D grass tufts.
    const double PadFactor = (Flag == FlagStructure) ? 0.55 : 0.15;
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
            const double E0 = Sign * (ABx * (Py - A.Y) - ABy * (Px - A.X));
            if (E0 < -PadAB) continue;
            const double E1 = Sign * (BCx * (Py - B.Y) - BCy * (Px - B.X));
            if (E1 < -PadBC) continue;
            const double E2 = Sign * (CAx * (Py - C.Y) - CAy * (Px - C.X));
            if (E2 < -PadCA) continue;
            Flags[Row + Ix] |= Flag;
        }
    }
}

void FVenueGroundMask::MarkBatch(const FBatch& Batch, uint8 Flag)
{
    if (Flag == 0u || Flags.IsEmpty()) return;
    for (int32 I = 0; I + 2 < Batch.Indices.Num(); I += 3)
    {
        const FVector& A = Batch.Points[Batch.Indices[I]];
        const FVector& B = Batch.Points[Batch.Indices[I + 1]];
        const FVector& C = Batch.Points[Batch.Indices[I + 2]];
        MarkTriangle(A, B, C, Flag);
    }
}

void FVenueGroundMask::MarkMeshInstances(const TArray<FTransform>& Transforms, const FBox& LocalBounds,
                                         uint8 Flag, double PadCm)
{
    if (Flag == 0u || Flags.IsEmpty() || Transforms.IsEmpty() || !LocalBounds.IsValid) return;
    const double MinLx = LocalBounds.Min.X - PadCm;
    const double MaxLx = LocalBounds.Max.X + PadCm;
    const double MinLy = LocalBounds.Min.Y - PadCm;
    const double MaxLy = LocalBounds.Max.Y + PadCm;
    const double Z = LocalBounds.Min.Z;
    for (const FTransform& Tx : Transforms)
    {
        const FVector C0 = Tx.TransformPosition(FVector(MinLx, MinLy, Z));
        const FVector C1 = Tx.TransformPosition(FVector(MaxLx, MinLy, Z));
        const FVector C2 = Tx.TransformPosition(FVector(MaxLx, MaxLy, Z));
        const FVector C3 = Tx.TransformPosition(FVector(MinLx, MaxLy, Z));
        MarkTriangle(C0, C1, C2, Flag);
        MarkTriangle(C0, C2, C3, Flag);
    }
}

void FVenueGroundMask::MarkVenueLayer(int32 LayerId, const FBatch& Batch)
{
    const uint8 Flag = ClassifyMaskFlagForVenueLayer(LayerId);
    if (Flag == 0u || Flags.IsEmpty()) return;
    const bool bStructure = (Flag == FlagStructure);
    const FElevationSampler& Elev = GetSilverstoneElevation();
    for (int32 I = 0; I + 2 < Batch.Indices.Num(); I += 3)
    {
        const FVector& A = Batch.Points[Batch.Indices[I]];
        const FVector& B = Batch.Points[Batch.Indices[I + 1]];
        const FVector& C = Batch.Points[Batch.Indices[I + 2]];
        if (bStructure)
        {
            const double Cx = (A.X + B.X + C.X) * (1.0 / 3.0);
            const double Cy = (A.Y + B.Y + C.Y) * (1.0 / 3.0);
            const double LocalZMin = FMath::Min3(A.Z, B.Z, C.Z) - Elev.GroundElevationCm(Cx, Cy);
            if (LocalZMin > 450.0) continue; // ignore elevated bridge decks/roofs relative to 3D ground
        }
        MarkTriangle(A, B, C, Flag);
    }
}

void FVenueGroundMask::MarkRoad(const FLayout& Course)
{
    if (Flags.IsEmpty()) return;
    for (int32 I = 0; I < Samples; ++I)
    {
        const int32 J = (I + 1) % Samples;
        const double WI = Course.Width(I) + 215.0;
        const double WJ = Course.Width(J) + 215.0;
        const FVector A = Course.Offset(I, -WI);
        const FVector B = Course.Offset(I, WI);
        const FVector C = Course.Offset(J, WJ);
        const FVector D = Course.Offset(J, -WJ);
        MarkTriangle(A, B, C, FlagRoad);
        MarkTriangle(A, C, D, FlagRoad);
    }
}

void FVenueGroundMask::Finalize()
{
    if (Flags.IsEmpty()) return;
    ParallelFor(6, [this](int32 JobIdx)
    {
        switch (JobIdx)
        {
        case 0: ComputeDistanceField(Flags, FlagPaved | FlagGravel | FlagStructure | FlagRoad, false, DistNonGrass); break;
        case 1: ComputeDistanceField(Flags, FlagPaved | FlagGravel | FlagRoad, false, DistBorder); break;
        case 2: ComputeDistanceField(Flags, FlagStructure, false, DistBarrier); break;
        case 3: ComputeDistanceField(Flags, FlagRoad, false, DistRoadCenter); break;
        case 4: ComputeDistanceField(Flags, FlagGravel, false, DistGravel); break;
        case 5: ComputeDistanceField(Flags, 0u, true, DistGrass); break;
        default: break;
        }
    });
    bBuilt = true;
}

FLinearColor FVenueGroundMask::DistanceTextureBounds()
{
    return FLinearColor(
        float(MinX),
        float(MinY),
        float(1.0 / (MaxX - MinX)),
        float(1.0 / (MaxY - MinY)));
}

void FVenueGroundMask::BuildDistanceTexturePixels(TArray<FColor>& OutPixels) const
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
            const float BorderN  = FMath::Clamp(SampleBilinearM(DistBorder,  Gx, Gy) / 16.0f, 0.0f, 1.0f);
            const float BarrierN = FMath::Clamp(SampleBilinearM(DistBarrier, Gx, Gy) / 10.0f, 0.0f, 1.0f);
            const float GravelN  = FMath::Clamp(SampleBilinearM(DistGravel,  Gx, Gy) / 12.0f, 0.0f, 1.0f);
            const float GrassN   = FMath::Clamp(SampleBilinearM(DistGrass,   Gx, Gy) / 32.0f, 0.0f, 1.0f);
            RowOut[Tx] = FColor(
                uint8(FMath::RoundToInt(BorderN  * 255.0f)),
                uint8(FMath::RoundToInt(BarrierN * 255.0f)),
                uint8(FMath::RoundToInt(GravelN  * 255.0f)),
                uint8(FMath::RoundToInt(GrassN   * 255.0f)));
        }
    });
}

UTexture2D* FVenueGroundMask::CreateDistanceTexture(UObject* Outer) const
{
    TArray<FColor> Pixels;
    BuildDistanceTexturePixels(Pixels);
    if (Pixels.IsEmpty())
    {
        return nullptr;
    }
    UTexture2D* Tex = TourTrackCache::CreateGroundMaskTextureFromPixels(Outer, TEXT("T_SilverstoneGroundMask"), 2048, Pixels);
    if (Tex)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR GroundMask distance texture built %dx%d BGRA8"), 2048, 2048);
    }
    return Tex;
}

uint8 FVenueGroundMask::SampleFlags(double X, double Y) const
{
    int32 Ix = 0, Iy = 0;
    if (!bBuilt || !WorldToGrid(X, Y, Ix, Iy)) return 0u;
    return Flags[Iy * NX + Ix];
}

bool FVenueGroundMask::IsGrass(double X, double Y) const
{
    int32 Ix = 0, Iy = 0;
    if (!bBuilt || !WorldToGrid(X, Y, Ix, Iy)) return true;
    return Flags[Iy * NX + Ix] == 0u;
}

double FVenueGroundMask::ClearanceM(double X, double Y) const
{
    int32 Ix = 0, Iy = 0;
    if (!bBuilt || !WorldToGrid(X, Y, Ix, Iy)) return MaxDistThirds * DistUnitM;
    return double(DistNonGrass[Iy * NX + Ix]) * DistUnitM;
}

double FVenueGroundMask::BorderDistM(double X, double Y) const
{
    int32 Ix = 0, Iy = 0;
    if (!bBuilt || !WorldToGrid(X, Y, Ix, Iy)) return MaxDistThirds * DistUnitM;
    return double(DistBorder[Iy * NX + Ix]) * DistUnitM;
}

double FVenueGroundMask::BarrierDistM(double X, double Y) const
{
    int32 Ix = 0, Iy = 0;
    if (!bBuilt || !WorldToGrid(X, Y, Ix, Iy)) return MaxDistThirds * DistUnitM;
    return double(DistBarrier[Iy * NX + Ix]) * DistUnitM;
}

double FVenueGroundMask::RoadDistM(double X, double Y) const
{
    int32 Ix = 0, Iy = 0;
    if (!bBuilt || !WorldToGrid(X, Y, Ix, Iy)) return MaxDistThirds * DistUnitM;
    return double(DistRoadCenter[Iy * NX + Ix]) * DistUnitM;
}

double FVenueGroundMask::GravelDistM(double X, double Y) const
{
    int32 Ix = 0, Iy = 0;
    if (!bBuilt || !WorldToGrid(X, Y, Ix, Iy)) return MaxDistThirds * DistUnitM;
    return double(DistGravel[Iy * NX + Ix]) * DistUnitM;
}

double FVenueGroundMask::GrassDistM(double X, double Y) const
{
    int32 Ix = 0, Iy = 0;
    if (!bBuilt || !WorldToGrid(X, Y, Ix, Iy)) return MaxDistThirds * DistUnitM;
    return double(DistGrass[Iy * NX + Ix]) * DistUnitM;
}

double FVenueGroundMask::MicroReliefCm(double X, double Y) const
{
    if (!bBuilt) return 0.0;
    const double ClearM = ClearanceM(X, Y);
    // Keep all ground within 26.5 m of roads, runoff, infield paving, gravel, buildings or barriers
    // strictly at FieldHeight (-5 cm) so even stretched terrain triangles stay 100% below
    // InfieldPaving (-3.2..-2.3 cm) and TourGroundCheck / props stay 100% flush.
    const double SafeMask = FMath::SmoothStep(26.5, 44.0, ClearM);
    if (SafeMask <= 1e-4) return 0.0;
    const FVector2D P(X * 0.01, Y * 0.01); // metres
    const double Swell = FMath::PerlinNoise2D(P / 34.0 + FVector2D(3.7, 8.2));
    const double Mound = FMath::PerlinNoise2D(P / 14.5 + FVector2D(19.1, 4.3));
    const double Undul = FMath::PerlinNoise2D(P / 6.8 + FVector2D(11.4, 27.6));
    // Gentle positive rolling English meadow crowns (+6..+44 cm).
    const double RawCm = 18.0 + 17.0 * Swell + 8.5 * Mound + 3.5 * Undul;
    return SafeMask * FMath::Clamp(RawCm, 0.0, 46.0);
}

double FVenueGroundMask::EdgeDirtFactor(double X, double Y) const
{
    if (!bBuilt) return 0.0;
    const double BorderM = BorderDistM(X, Y);
    const double BarrM = BarrierDistM(X, Y);
    // Keep worn earth subtle & tight (~0.3..1.7 m) so narrow grass ribbons stay lush green.
    const double FromEdge = 0.72 * (1.0 - FMath::SmoothStep(0.3, 1.8, BorderM));
    const double FromBarr = 0.55 * (1.0 - FMath::SmoothStep(0.3, 1.8, BarrM));
    return FMath::Clamp(FMath::Max(FromEdge, FromBarr), 0.0, 1.0);
}

void BuildVergeApronSkirt(const FLayout& Course, const FVenueGroundMask& Mask, FBatch& OutSkirt)
{
    // Crisp, narrow 3-band beveled apron curb drop & soil-to-turf seam (~0.85 m total width).
    // Published to non-colliding Section 7 with M_Verge (UV1.x = 1.0 mown turf, UV1.y = soil blend).
    static constexpr double Bands[4] = {205.5, 215.5, 244.0, 292.0};
    static constexpr double Zs[4]    = {-0.18, -4.35, -4.85, -5.06};
    static constexpr double Dirt[4]  = {0.92,  0.60,  0.18,  0.00};

    const FElevationSampler& Elev = GetSilverstoneElevation();
    for (int32 I = 0; I < Samples; ++I)
    {
        const int32 J = (I + 1) % Samples;
        for (int32 Side = 0; Side < 2; ++Side)
        {
            const double S = Side ? 1.0 : -1.0;
            // Skip skirt where Venue paved runoff or gravel trap covers the immediate shoulder.
            const FVector ProbeI = Course.Offset(I, S * (Course.Width(I) + 255.0));
            const FVector ProbeJ = Course.Offset(J, S * (Course.Width(J) + 255.0));
            const uint8 FI = Mask.SampleFlags(ProbeI.X, ProbeI.Y);
            const uint8 FJ = Mask.SampleFlags(ProbeJ.X, ProbeJ.Y);
            constexpr uint8 HardMask = FVenueGroundMask::FlagPaved | FVenueGroundMask::FlagGravel | FVenueGroundMask::FlagStructure;
            if ((FI & HardMask) || (FJ & HardMask)) continue;

            // Organic width modulation along track so soil seam never looks ruler-straight.
            const double WobI = 18.0 * FMath::PerlinNoise1D(double(I) * 0.17 + Side * 17.3);
            const double WobJ = 18.0 * FMath::PerlinNoise1D(double(J) * 0.17 + Side * 17.3);

            for (int32 K = 0; K < 3; ++K)
            {
                const double W0I = Course.Width(I) + Bands[K] + (K >= 2 ? WobI : 0.0);
                const double W1I = Course.Width(I) + Bands[K + 1] + (K + 1 >= 2 ? WobI : 0.0);
                const double W0J = Course.Width(J) + Bands[K] + (K >= 2 ? WobJ : 0.0);
                const double W1J = Course.Width(J) + Bands[K + 1] + (K + 1 >= 2 ? WobJ : 0.0);

                auto SkirtPt = [&](int32 Row, double Lat, double ZOff) -> FVector
                {
                    const FVector Base = Course.Offset(Row, S * Lat, 0.0);
                    return FVector(Base.X, Base.Y, Elev.GroundElevationCm(Base.X, Base.Y) + ZOff);
                };
                const FVector P0I = SkirtPt(I, W0I, Zs[K]);
                const FVector P1I = SkirtPt(I, W1I, Zs[K + 1]);
                const FVector P0J = SkirtPt(J, W0J, Zs[K]);
                const FVector P1J = SkirtPt(J, W1J, Zs[K + 1]);

                const int32 First = OutSkirt.Points.Num();
                // Keep consistent upward-facing winding on both sides.
                if (Side == 1)
                {
                    OutSkirt.Quad(P1I, P1J, P0J, P0I, Turf);
                    const double Ds[4] = {Dirt[K + 1], Dirt[K + 1], Dirt[K], Dirt[K]};
                    for (int32 V = 0; V < 4; ++V)
                    {
                        const FVector& P = OutSkirt.Points[First + V];
                        OutSkirt.UVs.Emplace(P.X * 0.01, P.Y * 0.01);
                        OutSkirt.UV1.Emplace(1.0, Ds[V]);
                    }
                }
                else
                {
                    OutSkirt.Quad(P0I, P0J, P1J, P1I, Turf);
                    const double Ds[4] = {Dirt[K], Dirt[K], Dirt[K + 1], Dirt[K + 1]};
                    for (int32 V = 0; V < 4; ++V)
                    {
                        const FVector& P = OutSkirt.Points[First + V];
                        OutSkirt.UVs.Emplace(P.X * 0.01, P.Y * 0.01);
                        OutSkirt.UV1.Emplace(1.0, Ds[V]);
                    }
                }
            }
        }
    }
}

int32 ScatterTracksideGrass(const FLayout& Course, UProceduralMeshComponent* Parent,
                            const FVenueGroundMask& Mask)
{
    if (!Parent || !Mask.bBuilt) return 0;

    UStaticMesh* ShortMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_GrassTuftShort.SM_GrassTuftShort"));
    UStaticMesh* VergeMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_GrassTuftVerge.SM_GrassTuftVerge"));
    UStaticMesh* CloverMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_CloverWeedPatch.SM_CloverWeedPatch"));
    if (!ShortMesh || !VergeMesh || !CloverMesh)
    {
        UE_LOG(LogTemp, Warning, TEXT("TOUR grass clump assets missing (Short=%d Verge=%d Clover=%d)"),
               ShortMesh != nullptr, VergeMesh != nullptr, CloverMesh != nullptr);
        return 0;
    }

    TArray<FTransform> ShortXforms;
    TArray<FTransform> VergeXforms;
    TArray<FTransform> CloverXforms;
    ShortXforms.Reserve(22000);
    VergeXforms.Reserve(14000);
    CloverXforms.Reserve(7000);

    FRandomStream Rng(202612);
    FBox2D CourseBounds(ForceInit);
    for (const FVector& P : Course.Line) CourseBounds += FVector2D(P.X, P.Y);

    // 10 m precomputed point-in-polygon LUT (0=out, 1=in, 2=boundary -> exact fallback).
    // Replaces ~140k x 2,946 = 412M point-in-polygon checks (~938 ms) with O(1) lookups (~15 ms).
    auto ExactInside = [&Course, &CourseBounds](double X, double Y) -> bool
    {
        if (!CourseBounds.IsInside(FVector2D(X, Y))) return false;
        bool bIn = false;
        for (int32 I = 0, J = Samples - 1; I < Samples; J = I++)
        {
            const FVector& A = Course.Line[I];
            const FVector& B = Course.Line[J];
            if ((A.Y > Y) != (B.Y > Y) && X < (B.X - A.X) * (Y - A.Y) / (B.Y - A.Y) + A.X) bIn = !bIn;
        }
        return bIn;
    };

    constexpr double LutStepCm = 1000.0; // 10 m
    const double LutMinX = FMath::FloorToDouble((CourseBounds.Min.X - 2000.0) / LutStepCm) * LutStepCm;
    const double LutMinY = FMath::FloorToDouble((CourseBounds.Min.Y - 2000.0) / LutStepCm) * LutStepCm;
    const int32 LutNX = FMath::CeilToInt((CourseBounds.Max.X + 2000.0 - LutMinX) / LutStepCm) + 1;
    const int32 LutNY = FMath::CeilToInt((CourseBounds.Max.Y + 2000.0 - LutMinY) / LutStepCm) + 1;
    TArray<uint8> InsideLut;
    InsideLut.SetNumUninitialized(LutNX * LutNY);
    ParallelFor(LutNY, [&](int32 Iy)
    {
        const double Y0 = LutMinY + Iy * LutStepCm;
        const double Y1 = Y0 + LutStepCm;
        for (int32 Ix = 0; Ix < LutNX; ++Ix)
        {
            const double X0 = LutMinX + Ix * LutStepCm;
            const double X1 = X0 + LutStepCm;
            const bool C00 = ExactInside(X0, Y0);
            const bool C10 = ExactInside(X1, Y0);
            const bool C01 = ExactInside(X0, Y1);
            const bool C11 = ExactInside(X1, Y1);
            InsideLut[Iy * LutNX + Ix] = (C00 == C10 && C00 == C01 && C00 == C11) ? (C00 ? 1u : 0u) : 2u;
        }
    });
    // Mark cells straddling any polygon vertex/edge as boundary (2u) so concave tips stay 100% exact.
    for (int32 I = 0; I < Samples; ++I)
    {
        const int32 Cx = FMath::FloorToInt((Course.Line[I].X - LutMinX) / LutStepCm);
        const int32 Cy = FMath::FloorToInt((Course.Line[I].Y - LutMinY) / LutStepCm);
        for (int32 Dy = -1; Dy <= 1; ++Dy)
        {
            for (int32 Dx = -1; Dx <= 1; ++Dx)
            {
                const int32 Ix = Cx + Dx, Iy = Cy + Dy;
                if (Ix >= 0 && Ix < LutNX && Iy >= 0 && Iy < LutNY)
                    InsideLut[Iy * LutNX + Ix] = 2u;
            }
        }
    }

    auto IsInsideCircuit = [&ExactInside, &InsideLut, LutMinX, LutMinY, LutNX, LutNY, LutStepCm](double X, double Y) -> bool
    {
        const int32 Ix = FMath::FloorToInt((X - LutMinX) / LutStepCm);
        const int32 Iy = FMath::FloorToInt((Y - LutMinY) / LutStepCm);
        if (Ix < 0 || Ix >= LutNX || Iy < 0 || Iy >= LutNY) return false;
        const uint8 State = InsideLut[Iy * LutNX + Ix];
        return State == 2u ? ExactInside(X, Y) : (State == 1u);
    };
    auto GrassZ = [&Mask, &IsInsideCircuit](double X, double Y, double ApproxTrackDistCm) -> double
    {
        const bool bIn = IsInsideCircuit(X, Y);
        return TerrainSurfaceZCm(X, Y, &Mask, ApproxTrackDistCm, bIn);
    };
    auto SurfaceRot = [&GrassZ](double X, double Y, double ApproxTrackDistCm, double YawDeg) -> FRotator
    {
        const double Hc = GrassZ(X, Y, ApproxTrackDistCm);
        const double Hx = GrassZ(X + 120.0, Y, ApproxTrackDistCm);
        const double Hy = GrassZ(X, Y + 120.0, ApproxTrackDistCm);
        const FVector N = FVector(-(Hx - Hc) / 120.0, -(Hy - Hc) / 120.0, 1.0).GetSafeNormal();
        const FQuat Tilt = FQuat::FindBetweenNormals(FVector::UpVector, N);
        const FQuat Spin(FVector::UpVector, FMath::DegreesToRadians(YawDeg));
        return (Tilt * Spin).Rotator();
    };

    // ------------------------------------------------------------------ Zone A: Dense closely-mown kerb & apron verge ribbon
    for (int32 I = 0; I < Samples; ++I)
    {
        const FVector Along = Course.Along(I);
        for (int32 Side = 0; Side < 2; ++Side)
        {
            const double S = Side ? 1.0 : -1.0;
            const double W = Course.Width(I);
            // 2 staggered clusters per 2 m row kissing the weathered soil lip (2.22..5.40 m).
            for (int32 Sub = 0; Sub < 2; ++Sub)
            {
                const double AlongOff = (Sub - 0.5) * 100.0 + Rng.FRandRange(-24.0, 24.0);
                // Inner verge row right next to apron drop (2.24..3.25 m).
                {
                    const double LatOff = W + Rng.FRandRange(224.0, 325.0);
                    const FVector P = Course.Offset(I, S * LatOff) + Along * AlongOff;
                    if (Mask.IsGrass(P.X, P.Y))
                    {
                        const double Z = GrassZ(P.X, P.Y, LatOff) - 0.3;
                        const double Yaw = Rng.FRandRange(0.0, 360.0);
                        const double Roll = Rng.FRand();
                        const double Sxy = Rng.FRandRange(0.95, 1.32);
                        const double Sz = Rng.FRandRange(0.80, 1.12);
                        const FTransform Tx(SurfaceRot(P.X, P.Y, LatOff, Yaw), FVector(P.X, P.Y, Z), FVector(Sxy, Sxy, Sz));
                        if (Roll < 0.52) VergeXforms.Add(Tx);
                        else if (Roll < 0.78) CloverXforms.Add(Tx);
                        else ShortXforms.Add(Tx);
                    }
                }
                // Secondary overlapping turf carpet row (3.25..5.25 m).
                {
                    const double LatOff = W + Rng.FRandRange(325.0, 525.0);
                    const FVector P = Course.Offset(I, S * LatOff) + Along * AlongOff;
                    if (Mask.IsGrass(P.X, P.Y))
                    {
                        const double Z = GrassZ(P.X, P.Y, LatOff) - 0.3;
                        const double Yaw = Rng.FRandRange(0.0, 360.0);
                        const double Roll = Rng.FRand();
                        const double Sxy = Rng.FRandRange(1.05, 1.42);
                        const double Sz = Rng.FRandRange(0.82, 1.14);
                        const FTransform Tx(SurfaceRot(P.X, P.Y, LatOff, Yaw), FVector(P.X, P.Y, Z), FVector(Sxy, Sxy, Sz));
                        if (Roll < 0.16) VergeXforms.Add(Tx);
                        else if (Roll < 0.38) CloverXforms.Add(Tx);
                        else ShortXforms.Add(Tx);
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------ Zone B & C: Gravel/runoff/barrier borders + overlapping infield sward
    // Walk the 1.0 m occupancy grid with stride 2 (2.0 m cells) so 1.4-1.9 m scaled grass swards overlap smoothly at ~80 FPS.
    for (int32 Iy = 1; Iy < FVenueGroundMask::NY - 1; Iy += 2)
    {
        for (int32 Ix = 1; Ix < FVenueGroundMask::NX - 1; Ix += 2)
        {
            const int32 Idx = Iy * FVenueGroundMask::NX + Ix;
            if (Mask.Flags[Idx] != 0u) continue; // strictly grass only

            const double RoadM = double(Mask.DistRoadCenter[Idx]) * FVenueGroundMask::DistUnitM;
            if (RoadM > 52.0) continue;

            const double BorderM = double(Mask.DistBorder[Idx]) * FVenueGroundMask::DistUnitM;
            const double BarrM = double(Mask.DistBarrier[Idx]) * FVenueGroundMask::DistUnitM;
            const double BaseX = FVenueGroundMask::MinX + (Ix + 0.5) * FVenueGroundMask::CellCm;
            const double BaseY = FVenueGroundMask::MinY + (Iy + 0.5) * FVenueGroundMask::CellCm;

            if (RoadM < 3.0 && BorderM < 3.0 && BarrM > 2.2) continue;

            const bool bNearBorderOrBarrier = (BorderM <= 2.4) || (BarrM <= 2.2);
            const double H0 = Hash21(Ix, Iy, 11u);
            const double H1 = Hash21(Ix, Iy, 29u);
            const double H2 = Hash21(Ix, Iy, 47u);
            const double H3 = Hash21(Ix, Iy, 73u);
            const double ApproxTrackDistCm = (RoadM + 9.5) * 100.0;

            if (bNearBorderOrBarrier)
            {
                if (H0 > 0.78) continue;
                const double Px = BaseX + (H1 - 0.5) * 145.0;
                const double Py = BaseY + (H2 - 0.5) * 145.0;
                if (!Mask.IsGrass(Px, Py)) continue;
                const double Z = GrassZ(Px, Py, ApproxTrackDistCm) - 0.3;
                const double Sxy = 1.00 + 0.42 * H3;
                const double Sz = 0.82 + 0.32 * Hash21(Ix, Iy, 97u);
                const FTransform Tx(SurfaceRot(Px, Py, ApproxTrackDistCm, H1 * 360.0), FVector(Px, Py, Z), FVector(Sxy, Sxy, Sz));
                if (H0 < 0.36) VergeXforms.Add(Tx);
                else if (H0 < 0.58) CloverXforms.Add(Tx);
                else ShortXforms.Add(Tx);
            }
            else
            {
                // P1.3: Gradual mid-field taper out to 52 m with wide low-profile grass clumps
                // that pair invisibly with M_GrassTuft's 36-86 m WPO height-scale fade-out.
                const double KeepProb = RoadM < 18.0 ? 0.74 : (RoadM < 32.0 ? 0.42 : (RoadM < 44.0 ? 0.20 : 0.10));
                if (H0 > KeepProb) continue;
                const double Px = BaseX + (H1 - 0.5) * 165.0;
                const double Py = BaseY + (H2 - 0.5) * 165.0;
                if (!Mask.IsGrass(Px, Py)) continue;
                const double Z = GrassZ(Px, Py, ApproxTrackDistCm) - 0.3;
                const double MidStretch = RoadM > 28.0 ? 1.22 : 1.0;
                const double MidFlatten = RoadM > 28.0 ? 0.78 : 1.0;
                const double Sxy = (1.12 + 0.48 * H3) * MidStretch;
                const double Sz = (0.85 + 0.30 * Hash21(Ix, Iy, 131u)) * MidFlatten;
                const FTransform Tx(SurfaceRot(Px, Py, ApproxTrackDistCm, H2 * 360.0), FVector(Px, Py, Z), FVector(Sxy, Sxy, Sz));
                if (H0 < KeepProb * 0.22) CloverXforms.Add(Tx);
                else ShortXforms.Add(Tx);
            }
        }
    }

    auto PublishGrass = [Parent](UStaticMesh* Mesh, const TArray<FTransform>& Transforms,
                                 int32 StartCullCm, int32 EndCullCm, bool bCastShadow) -> int32
    {
        if (!Mesh || Transforms.IsEmpty()) return 0;
        // Native ISM with Nanite uses GPU-driven per-instance culling (much faster than HISM on Nanite).
        auto* ISM = NewObject<UInstancedStaticMeshComponent>(Parent->GetOwner());
        ISM->SetMobility(EComponentMobility::Static);
        ISM->SetupAttachment(Parent);
        ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        ISM->SetGenerateOverlapEvents(false);
        ISM->SetCanEverAffectNavigation(false);
        ISM->SetCastShadow(bCastShadow);
        ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
        ISM->bVisibleInRayTracing = false;
        ISM->bAffectDistanceFieldLighting = false;
        ISM->SetCullDistances(StartCullCm, EndCullCm);
        ISM->SetStaticMesh(Mesh);
        ISM->AddInstances(Transforms, false, false, false);
        ISM->RegisterComponent();
        return Transforms.Num();
    };

    // Extended cull windows sit cleanly beyond M_GrassTuft's 36-86 m WPO height-taper
    // so blades shrink invisibly into the 2K M_Verge turf before culling.
    const int32 NShort = PublishGrass(ShortMesh, ShortXforms, 5500, 9400, false);
    const int32 NVerge = PublishGrass(VergeMesh, VergeXforms, 7200, 11800, false);
    const int32 NClover = PublishGrass(CloverMesh, CloverXforms, 4500, 8200, false);
    UE_LOG(LogTemp, Display, TEXT("TOUR grass tufts short=%d verge=%d clover=%d total=%d"),
           NShort, NVerge, NClover, NShort + NVerge + NClover);
    return NShort + NVerge + NClover;
}
}
