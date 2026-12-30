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

void BuildVenueEdgeTransitionSkirts(const UProceduralMeshComponent* LandscapeMesh,
                                    int32 GravelL32Section, int32 RunoffL55Section,
                                    const FVenueGroundMask& Mask, FBatch& OutSkirt)
{
    if (!LandscapeMesh || !Mask.bBuilt) return;
    const FElevationSampler& Elev = GetSilverstoneElevation();

    auto AppendLayerSkirt = [&](int32 SectionIdx, bool bIsGravel)
    {
        if (SectionIdx == INDEX_NONE) return;
        const FProcMeshSection* Sec = const_cast<UProceduralMeshComponent*>(LandscapeMesh)->GetProcMeshSection(SectionIdx);
        if (!Sec || Sec->ProcVertexBuffer.IsEmpty() || Sec->ProcIndexBuffer.Num() < 3) return;

        // Quantize XY to 2 cm grid so duplicate split vertices along seams share identical edge keys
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
        EdgeMap.Reserve(Sec->ProcIndexBuffer.Num());

        const auto& Verts = Sec->ProcVertexBuffer;
        const auto& Idx = Sec->ProcIndexBuffer;
        for (int32 T = 0; T + 2 < Idx.Num(); T += 3)
        {
            const FVector P[3] = { Verts[Idx[T]].Position, Verts[Idx[T + 1]].Position, Verts[Idx[T + 2]].Position };
            const uint64 K[3] = { QuantKey(P[0]), QuantKey(P[1]), QuantKey(P[2]) };
            for (int32 E = 0; E < 3; ++E)
            {
                const int32 E1 = (E + 1) % 3;
                const int32 E2 = (E + 2) % 3;
                if (K[E] == K[E1]) continue;
                const TPair<uint64, uint64> Key = (K[E] < K[E1]) ? TPair<uint64, uint64>(K[E], K[E1])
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
            if (Len < 8.0) continue;
            FVector2D OutN(Dir2D.Y / Len, -Dir2D.X / Len);
            const FVector2D ToOpp(E.Opp.X - E.A.X, E.Opp.Y - E.A.Y);
            if (FVector2D::DotProduct(OutN, ToOpp) > 0.0)
            {
                OutN = -OutN;
            }

            const FVector2D Mid2D(0.5 * (E.A.X + E.B.X), 0.5 * (E.A.Y + E.B.Y));
            const FVector2D Probe = Mid2D + OutN * 52.0;
            if (!Mask.IsGrass(Probe.X, Probe.Y)) continue;

            // Organic 42..55 cm skirt width from deterministic spatial noise
            const double WidthA = 48.0 + 7.0 * FMath::PerlinNoise2D(FVector2D(E.A.X, E.A.Y) * 0.0025);
            const double WidthB = 48.0 + 7.0 * FMath::PerlinNoise2D(FVector2D(E.B.X, E.B.Y) * 0.0025);

            // Slightly inset inner edge sits 2 mm above slab lip; outer edge lands cleanly flush on M_Verge
            const FVector2D InA2 = FVector2D(E.A.X, E.A.Y) - OutN * 8.0;
            const FVector2D InB2 = FVector2D(E.B.X, E.B.Y) - OutN * 8.0;
            const FVector2D OutA2 = FVector2D(E.A.X, E.A.Y) + OutN * WidthA;
            const FVector2D OutB2 = FVector2D(E.B.X, E.B.Y) + OutN * WidthB;

            const FVector IA(InA2.X, InA2.Y, E.A.Z + 0.22);
            const FVector IB(InB2.X, InB2.Y, E.B.Z + 0.22);
            const FVector OA(OutA2.X, OutA2.Y, Elev.GroundElevationCm(OutA2.X, OutA2.Y) + FieldHeight + 0.22);
            const FVector OB(OutB2.X, OutB2.Y, Elev.GroundElevationCm(OutB2.X, OutB2.Y) + FieldHeight + 0.22);

            // Ensure UE left-handed front-facing upward (+Z) winding (matching FBatch::Quad N = (D-A)^(B-A) = +Z)
            const FVector Cross = (IB - IA) ^ (OB - IA);
            const int32 Base = OutSkirt.Points.Num();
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
    };

    AppendLayerSkirt(GravelL32Section, true);
    AppendLayerSkirt(RunoffL55Section, false);
}

int32 ScatterTracksideGrass(const FLayout& Course, UProceduralMeshComponent* Parent,
                            const FVenueGroundMask& Mask)
{
    if (!Parent || !Mask.bBuilt) return 0;

    UStaticMesh* SwardMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_GrassSwardDense.SM_GrassSwardDense"));
    UStaticMesh* TussockMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_VergeTussockWild.SM_VergeTussockWild"));
    UStaticMesh* CloverMesh = LoadObject<UStaticMesh>(nullptr, TEXT("/Game/Track/SM_WeedCloverCluster.SM_WeedCloverCluster"));
    UMaterialInterface* SilverstoneMat = LoadObject<UMaterialInterface>(
        nullptr, TEXT("/Game/Track/MI_GrassTuft_Silverstone.MI_GrassTuft_Silverstone"));
    if (!SwardMesh || !TussockMesh || !CloverMesh)
    {
        UE_LOG(LogTemp, Warning, TEXT("TOUR Wave 1 grass clump assets missing (Sward=%d Tussock=%d Clover=%d)"),
               SwardMesh != nullptr, TussockMesh != nullptr, CloverMesh != nullptr);
        return 0;
    }

    TArray<FTransform> SwardXforms;
    TArray<FTransform> TussockXforms;
    TArray<FTransform> CloverXforms;
    SwardXforms.Reserve(26000);
    TussockXforms.Reserve(18000);
    CloverXforms.Reserve(10000);

    FRandomStream Rng(202612);
    FBox2D CourseBounds(ForceInit);
    for (const FVector& P : Course.Line) CourseBounds += FVector2D(P.X, P.Y);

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

    // Exact 2D spatial-hash clearance against every Silverstone centerline segment (O(1) lookup)
    // so zero 3D grass tufts ever intrude inside Width + 205 cm on tight hairpin insides or grid boundaries.
    constexpr double SegCellCm = 2400.0;
    TMap<FIntPoint, TArray<int32>> RoadSegBuckets;
    RoadSegBuckets.Reserve(Samples);
    for (int32 I = 0; I < Samples; ++I)
    {
        const FVector& A = Course.Line[I];
        const FVector& B = Course.Line[(I + 1) % Samples];
        const double Pad = Course.Width(I) + 230.0;
        const int32 X0 = FMath::FloorToInt((FMath::Min(A.X, B.X) - Pad) / SegCellCm);
        const int32 X1 = FMath::FloorToInt((FMath::Max(A.X, B.X) + Pad) / SegCellCm);
        const int32 Y0 = FMath::FloorToInt((FMath::Min(A.Y, B.Y) - Pad) / SegCellCm);
        const int32 Y1 = FMath::FloorToInt((FMath::Max(A.Y, B.Y) + Pad) / SegCellCm);
        for (int32 Cy = Y0; Cy <= Y1; ++Cy)
            for (int32 Cx = X0; Cx <= X1; ++Cx)
                RoadSegBuckets.FindOrAdd(FIntPoint(Cx, Cy)).Add(I);
    }
    auto IsClearOfTrackEdge = [&Course, &RoadSegBuckets, SegCellCm](double X, double Y) -> bool
    {
        const FIntPoint Key(FMath::FloorToInt(X / SegCellCm), FMath::FloorToInt(Y / SegCellCm));
        const TArray<int32>* Bucket = RoadSegBuckets.Find(Key);
        if (!Bucket) return true;
        for (int32 SegIdx : *Bucket)
        {
            const FVector& A = Course.Line[SegIdx];
            const FVector& B = Course.Line[(SegIdx + 1) % Samples];
            const double DX = B.X - A.X, DY = B.Y - A.Y;
            const double Len2 = DX * DX + DY * DY;
            const double T = (Len2 > 1e-6) ? FMath::Clamp(((X - A.X) * DX + (Y - A.Y) * DY) / Len2, 0.0, 1.0) : 0.0;
            const double PX = A.X + DX * T, PY = A.Y + DY * T;
            const double Dist2 = (X - PX) * (X - PX) + (Y - PY) * (Y - PY);
            const double MinDist = Course.Width(SegIdx) + 206.0;
            if (Dist2 < MinDist * MinDist) return false;
        }
        return true;
    };

    // ------------------------------------------------------------------ Zone A: Dense kerb & apron verge ribbon (0.3..4.2 m outside apron)
    for (int32 I = 0; I < Samples; ++I)
    {
        const FVector Along = Course.Along(I);
        for (int32 Side = 0; Side < 2; ++Side)
        {
            const double S = Side ? 1.0 : -1.0;
            const double W = Course.Width(I);
            for (int32 Sub = 0; Sub < 2; ++Sub)
            {
                const double AlongOff = (Sub - 0.5) * 100.0 + Rng.FRandRange(-28.0, 28.0);
                // Innermost kerb/apron lip row (2.30..3.35 m from tarmac edge -> ~0.2..1.25 m outside apron)
                {
                    const double LatOff = W + Rng.FRandRange(230.0, 335.0);
                    const FVector P = Course.Offset(I, S * LatOff) + Along * AlongOff;
                    if (Mask.IsGrass(P.X, P.Y) && IsClearOfTrackEdge(P.X, P.Y))
                    {
                        const double Z = GrassZ(P.X, P.Y, LatOff) - 0.6;
                        const double Yaw = Rng.FRandRange(0.0, 360.0);
                        const double Roll = Rng.FRand();
                        const double Sxy = Rng.FRandRange(0.92, 1.24);
                        const double Sz = Rng.FRandRange(0.84, 1.12);
                        const FTransform Tx(SurfaceRot(P.X, P.Y, LatOff, Yaw), FVector(P.X, P.Y, Z), FVector(Sxy, Sxy, Sz));
                        if (Roll < 0.36) TussockXforms.Add(Tx);
                        else if (Roll < 0.56) CloverXforms.Add(Tx);
                        else SwardXforms.Add(Tx);
                    }
                }
                // Secondary dense overlapping verge sward row (3.35..5.60 m)
                if (Sub == 0 || Rng.FRand() < 0.65)
                {
                    const double LatOff = W + Rng.FRandRange(335.0, 560.0);
                    const FVector P = Course.Offset(I, S * LatOff) + Along * AlongOff;
                    if (Mask.IsGrass(P.X, P.Y) && IsClearOfTrackEdge(P.X, P.Y))
                    {
                        const double Z = GrassZ(P.X, P.Y, LatOff) - 0.6;
                        const double Yaw = Rng.FRandRange(0.0, 360.0);
                        const double Roll = Rng.FRand();
                        const double Sxy = Rng.FRandRange(0.98, 1.32);
                        const double Sz = Rng.FRandRange(0.84, 1.14);
                        const FTransform Tx(SurfaceRot(P.X, P.Y, LatOff, Yaw), FVector(P.X, P.Y, Z), FVector(Sxy, Sxy, Sz));
                        if (Roll < 0.18) CloverXforms.Add(Tx);
                        else SwardXforms.Add(Tx);
                    }
                }
            }
        }
    }

    // ------------------------------------------------------------------ Zone B & C: Barrier/gravel-foot seam (0.15-1.4 m) & 0.3-14 m verge corridor
    // Concentrated tightly in the high-impact near-track corridor (NOT wasted 45 m out in the infield!).
    constexpr int32 MaxTotalSilverstoneTufts = 52000;
    for (int32 Iy = 1; Iy < FVenueGroundMask::NY - 1; ++Iy)
    {
        for (int32 Ix = 1; Ix < FVenueGroundMask::NX - 1; ++Ix)
        {
            if (SwardXforms.Num() + TussockXforms.Num() + CloverXforms.Num() >= MaxTotalSilverstoneTufts) break;
            const int32 Idx = Iy * FVenueGroundMask::NX + Ix;
            if (Mask.Flags[Idx] != 0u) continue; // strictly grass only

            const double BorderM = double(Mask.DistBorder[Idx]) * FVenueGroundMask::DistUnitM;
            const double BarrM = double(Mask.DistBarrier[Idx]) * FVenueGroundMask::DistUnitM;
            const double GravelM = double(Mask.DistGravel[Idx]) * FVenueGroundMask::DistUnitM;
            const double RoadM = double(Mask.DistRoadCenter[Idx]) * FVenueGroundMask::DistUnitM;

            const bool bBarrierSeam = (BarrM >= 0.15 && BarrM <= 1.65);
            const bool bGravelSeam = (GravelM >= 0.15 && GravelM <= 1.55);
            const bool bBorderSeam = (BorderM >= 0.30 && BorderM <= 2.20);
            const bool bInCorridor = (BorderM >= 0.30 && BorderM <= 9.5);

            if (!bBarrierSeam && !bGravelSeam && !bInCorridor) continue;
            // Use 1.0 m cells on the barrier/gravel/border seam for dense continuous sward (zero lonely polka-dots!)
            if (!bBarrierSeam && !bGravelSeam && !bBorderSeam && ((Ix & 1) != 0 || (Iy & 1) != 0)) continue;
            // Skip immediate track shoulder already densely covered by Zone A
            if (RoadM < 3.4 && !bBarrierSeam && !bGravelSeam) continue;

            const double BaseX = FVenueGroundMask::MinX + (Ix + 0.5) * FVenueGroundMask::CellCm;
            const double BaseY = FVenueGroundMask::MinY + (Iy + 0.5) * FVenueGroundMask::CellCm;
            const double H0 = Hash21(Ix, Iy, 11u);
            const double H1 = Hash21(Ix, Iy, 29u);
            const double H2 = Hash21(Ix, Iy, 47u);
            const double H3 = Hash21(Ix, Iy, 73u);
            const double ApproxTrackDistCm = (RoadM + 9.5) * 100.0;

            if (bBarrierSeam || bGravelSeam)
            {
                // High-impact tall wild fescue tussocks & weeds hugging every Armco rail, wall base & gravel lip!
                const double KeepProb = bBarrierSeam ? 0.58 : 0.52;
                if (H0 > KeepProb) continue;
                const double Px = BaseX + (H1 - 0.5) * 85.0;
                const double Py = BaseY + (H2 - 0.5) * 85.0;
                if (!Mask.IsGrass(Px, Py) || Mask.RoadDistM(Px, Py) < 0.85 || !IsClearOfTrackEdge(Px, Py)) continue;
                const double Z = GrassZ(Px, Py, ApproxTrackDistCm) - 0.8;
                const double Sxy = 0.90 + 0.36 * H3;
                const double Sz = 0.85 + 0.30 * Hash21(Ix, Iy, 97u);
                const FTransform Tx(SurfaceRot(Px, Py, ApproxTrackDistCm, H1 * 360.0), FVector(Px, Py, Z), FVector(Sxy, Sxy, Sz));
                if (H0 < KeepProb * 0.68) TussockXforms.Add(Tx);
                else if (H0 < KeepProb * 0.84) CloverXforms.Add(Tx);
                else SwardXforms.Add(Tx);
            }
            else if (bBorderSeam)
            {
                // Continuous dense overlapping verge ribbon (0.3..2.2 m along kerbs, runoff & gravel lips)
                if (H0 > 0.56) continue;
                const double Px = BaseX + (H1 - 0.5) * 90.0;
                const double Py = BaseY + (H2 - 0.5) * 90.0;
                if (!Mask.IsGrass(Px, Py) || Mask.RoadDistM(Px, Py) < 0.85 || !IsClearOfTrackEdge(Px, Py)) continue;
                const double Z = GrassZ(Px, Py, ApproxTrackDistCm) - 0.6;
                const double Sxy = 0.96 + 0.34 * H3;
                const double Sz = 0.84 + 0.26 * Hash21(Ix, Iy, 97u);
                const FTransform Tx(SurfaceRot(Px, Py, ApproxTrackDistCm, H2 * 360.0), FVector(Px, Py, Z), FVector(Sxy, Sxy, Sz));
                if (H0 < 0.16) TussockXforms.Add(Tx);
                else if (H0 < 0.24) CloverXforms.Add(Tx);
                else SwardXforms.Add(Tx);
            }
            else
            {
                // Dense near-track verge tapering smoothly out by 9.5 m (zero isolated dots in mowed midfield!)
                const double KeepProb = (BorderM < 5.2) ? 0.62 : 0.24;
                if (H0 > KeepProb) continue;
                const double Px = BaseX + (H1 - 0.5) * 145.0;
                const double Py = BaseY + (H2 - 0.5) * 145.0;
                if (!Mask.IsGrass(Px, Py) || Mask.RoadDistM(Px, Py) < 0.85 || !IsClearOfTrackEdge(Px, Py)) continue;
                const double Z = GrassZ(Px, Py, ApproxTrackDistCm) - 0.6;
                const double Sxy = 1.04 + 0.38 * H3;
                const double Sz = 0.78 + 0.24 * Hash21(Ix, Iy, 131u);
                const FTransform Tx(SurfaceRot(Px, Py, ApproxTrackDistCm, H2 * 360.0), FVector(Px, Py, Z), FVector(Sxy, Sxy, Sz));
                if (H0 < KeepProb * 0.12) CloverXforms.Add(Tx);
                else SwardXforms.Add(Tx);
            }
        }
    }

    auto PublishGrass = [Parent, SilverstoneMat](UStaticMesh* Mesh, const TArray<FTransform>& Transforms,
                                                 int32 StartCullCm, int32 EndCullCm) -> int32
    {
        if (!Mesh || Transforms.IsEmpty()) return 0;
        auto* ISM = NewObject<UInstancedStaticMeshComponent>(Parent->GetOwner());
        ISM->SetMobility(EComponentMobility::Static);
        ISM->SetupAttachment(Parent);
        ISM->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        ISM->SetGenerateOverlapEvents(false);
        ISM->SetCanEverAffectNavigation(false);
        ISM->SetCastShadow(false);
        ISM->ShadowCacheInvalidationBehavior = EShadowCacheInvalidationBehavior::Static;
        ISM->bVisibleInRayTracing = false;
        ISM->bAffectDistanceFieldLighting = false;
        // T1.2: Explicitly disable WPO evaluation & velocity writes so Nanite runs 100% fixed-function raster.
        ISM->bEvaluateWorldPositionOffset = false;
        ISM->bWorldPositionOffsetWritesVelocity = false;
        ISM->bEvaluateWorldPositionOffsetInRayTracing = false;
        ISM->WorldPositionOffsetDisableDistance = 1;
        ISM->UpdateInitialEvaluateWorldPositionOffset();
        ISM->SetCullDistances(StartCullCm, EndCullCm);
        ISM->SetStaticMesh(Mesh);
        if (SilverstoneMat) ISM->SetMaterial(0, SilverstoneMat);
        ISM->AddInstances(Transforms, false, false, false);
        ISM->RegisterComponent();
        return Transforms.Num();
    };

    // T1.2: Staggered 45-85 m ISM cull windows (zero WPO) with natural varied tuft scale matching M_Verge albedo.
    const int32 NSward = PublishGrass(SwardMesh, SwardXforms, 4800, 7600);
    const int32 NTussock = PublishGrass(TussockMesh, TussockXforms, 5400, 8500);
    const int32 NClover = PublishGrass(CloverMesh, CloverXforms, 4500, 6800);
    UE_LOG(LogTemp, Display, TEXT("TOUR Silverstone Wave 1 grass tufts sward=%d tussock=%d clover=%d total=%d"),
           NSward, NTussock, NClover, NSward + NTussock + NClover);
    return NSward + NTussock + NClover;
}
}
