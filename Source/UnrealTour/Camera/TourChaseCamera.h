#pragma once

#include "CoreMinimal.h"

// All offsets are relative to the level heading of the car, in cm and degrees.
struct FTourChaseCamera
{
    enum class EView : uint8 { Close, Far, Hood };
    EView View=EView::Close;
    FVector Offset=FVector(-905,0,176);
    FRotator Aim=FRotator(-6,0,0);
    double Fov=58.;
    FRotator BodyLean=FRotator::ZeroRotator;
    double BodyHeave=0.;
    double LongitudinalG=0., LateralG=0.;

    void CycleView();
    void Reset();
    void Update(double Dt, const FVector& VelocityMps, double Heading, double YawRateDeg, double Kerb);
    static double KerbAt(double Station, double SignedOffset, double HalfWidth);

private:
    struct FSpring
    {
        double Value=0., Rate=0.;
        double Advance(double Target, double Frequency, double Dt);
    };
    FSpring Speed, Surge, Sway, YawLag, Rumble;
    FVector PreviousVelocity=FVector::ZeroVector;
    double PreviousDt=0., Phase=0.;
};
