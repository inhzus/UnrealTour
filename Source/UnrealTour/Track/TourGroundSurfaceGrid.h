#pragma once

#include "CoreMinimal.h"

namespace TourCircuit
{
// Lock-free immutable 2-bit packed ground-surface occupancy grid built once on GT
// directly from FVenueGroundMask::Flags (Silverstone, 1.0 m cells) or
// FSpaGroundMask::Flags (Spa-Francorchamps, 1.5 m cells).
// Safe for concurrent 960 Hz Chaos ParallelFor reads (~2 ns/sample, zero allocations,
// zero UObject access, zero FlagRoad border bleed onto adjacent grass verges).
struct FGroundSurfaceGrid
{
    static constexpr uint8 CodeGrass = 0u;
    static constexpr uint8 CodePavedRunoff = 1u;
    static constexpr uint8 CodeGravel = 2u;

    int32 NX = 0;
    int32 NY = 0;
    double MinXCm = 0.0;
    double MinYCm = 0.0;
    double CellCm = 100.0;
    double InvCellCm = 0.01;
    TArray<uint8> Packed2Bit; // 4 cells per byte (~0.85-0.90 MB at 1.0-1.5 m resolution)

    bool IsValid() const
    {
        return NX > 0 && NY > 0 && InvCellCm > 0.0
            && Packed2Bit.Num() >= int32((int64(NX) * int64(NY) + 3) / 4);
    }

    static TSharedRef<FGroundSurfaceGrid> BuildFromRawFlags(
        double InMinXCm, double InMinYCm, double InCellCm,
        int32 InNX, int32 InNY,
        const TArray<uint8>& RawFlags,
        uint8 FlagPaved, uint8 FlagGravel,
        uint8 FlagPavedShoulder = 0u)
    {
        TSharedRef<FGroundSurfaceGrid> Grid = MakeShared<FGroundSurfaceGrid>();
        if (InNX <= 0 || InNY <= 0 || !(InCellCm > 0.0) || RawFlags.Num() < InNX * InNY)
        {
            return Grid;
        }
        Grid->NX = InNX;
        Grid->NY = InNY;
        Grid->MinXCm = InMinXCm;
        Grid->MinYCm = InMinYCm;
        Grid->CellCm = InCellCm;
        Grid->InvCellCm = 1.0 / InCellCm;
        const int64 TotalCells = int64(InNX) * int64(InNY);
        Grid->Packed2Bit.SetNumZeroed(int32((TotalCells + 3) / 4));
        const uint8 PavedMask = uint8(FlagPaved | FlagPavedShoulder);
        for (int64 Idx = 0; Idx < TotalCells; ++Idx)
        {
            const uint8 F = RawFlags[int32(Idx)];
            uint8 Code = CodeGrass;
            if ((F & FlagGravel) != 0u)
            {
                Code = CodeGravel;
            }
            else if ((F & PavedMask) != 0u)
            {
                Code = CodePavedRunoff;
            }
            Grid->Packed2Bit[int32(Idx >> 2)] |= uint8(Code << ((Idx & 3) * 2));
        }
        return Grid;
    }

    bool SampleCodeCm(double WorldXCm, double WorldYCm, uint8& OutCode) const
    {
        if (!IsValid() || !FMath::IsFinite(WorldXCm) || !FMath::IsFinite(WorldYCm))
        {
            return false;
        }
        const int32 Ix = FMath::FloorToInt32((WorldXCm - MinXCm) * InvCellCm);
        const int32 Iy = FMath::FloorToInt32((WorldYCm - MinYCm) * InvCellCm);
        if (Ix < 0 || Ix >= NX || Iy < 0 || Iy >= NY)
        {
            return false;
        }
        const int64 Idx = int64(Iy) * int64(NX) + int64(Ix);
        OutCode = (Packed2Bit[int32(Idx >> 2)] >> ((Idx & 3) * 2)) & 0x3u;
        return true;
    }

    int64 CountCells(uint8 TargetCode) const
    {
        if (!IsValid()) return 0;
        const int64 Total = int64(NX) * int64(NY);
        int64 Count = 0;
        for (int64 Idx = 0; Idx < Total; ++Idx)
        {
            const uint8 Code = (Packed2Bit[int32(Idx >> 2)] >> ((Idx & 3) * 2)) & 0x3u;
            if (Code == TargetCode) ++Count;
        }
        return Count;
    }
};
} // namespace TourCircuit
