#pragma once
#include "TourTrack.h"

namespace TourCircuit
{
constexpr double Edge = ATourTrack::HalfWidth;
constexpr int32 Samples = 2946;
constexpr double Tau = 2 * UE_DOUBLE_PI;

// Distances in this interface are centimetres measured from the finish stripe.
struct FBend
{
    double Entry, Exit, SignedAngle;
};

struct FLayout
{
    TArray<FVector> Line;
    TArray<FBend> Bends;
    double Spacing = 0;
    FLayout();
    static double Width(int32 I);
    static double Wall(int32 I, int32 Side);
    FVector At(int32 I) const { return Line[(I + Samples) % Samples]; }
    FVector Along(int32 I) const { return (At(I+1) - At(I-1)).GetSafeNormal(); }
    FVector Right(int32 I) const { return FVector::UpVector ^ Along(I); }
    FVector Offset(int32 I, double Y, double Z = 0) const
    {
        return At(I) + Right(I)*Y + FVector(0,0,Z);
    }
    int32 Sample(double Distance) const { return FMath::RoundToInt(Distance / Spacing); }
};
}
