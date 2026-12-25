#pragma once
#include "TourTrack.h"
#include "TourCircuitSurvey.h"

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
    TArray<double> HalfWidths;
    TArray<double> LeftWalls;
    TArray<double> RightWalls;
    TArray<double> CamberRad;
    FBox Bounds = FBox(ForceInit);
    double Spacing = 0;
    FLayout();
    explicit FLayout(const FTourCircuitSurvey& Survey);
    static double Width(int32 I);
    static double Wall(int32 I, int32 Side);
    double WidthAt(int32 I) const
    {
        const int32 N = HalfWidths.Num();
        return N > 0 ? HalfWidths[((I % N) + N) % N] : Width(I);
    }
    double WallAt(int32 I, int32 Side) const
    {
        const int32 N = LeftWalls.Num();
        if (N > 0 && RightWalls.Num() == N)
        {
            const int32 W = ((I % N) + N) % N;
            return Side ? RightWalls[W] : LeftWalls[W];
        }
        return Wall(I, Side);
    }
    FVector At(int32 I) const
    {
        const int32 N = Line.Num();
        return N > 0 ? Line[((I % N) + N) % N] : FVector::ZeroVector;
    }
    FVector Along(int32 I) const { return (At(I+1) - At(I-1)).GetSafeNormal(); }
    FVector Right(int32 I) const { return (FVector::UpVector ^ Along(I)).GetSafeNormal(); }
    FVector Offset(int32 I, double Y, double Z = 0) const
    {
        return At(I) + Right(I)*Y + FVector(0,0,Z);
    }
    int32 Sample(double Distance) const { return FMath::RoundToInt(Distance / Spacing); }
};

TSharedRef<const FTourCircuitSurvey> BuildSilverstoneSurvey();
}
