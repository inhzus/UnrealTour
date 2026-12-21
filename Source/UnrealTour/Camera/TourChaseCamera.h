#pragma once

#include "CoreMinimal.h"

struct FTourLookInput
{
    enum class EGlance : uint8 { None, Left, Right, Rear };
    EGlance Glance=EGlance::None;
    FVector2D MouseDelta=FVector2D::ZeroVector;
    FVector2D Stick=FVector2D::ZeroVector;
    bool bDragging=false;
};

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
    bool bGlanceCut=false;

    void CycleView();
    void Reset();
    bool IsOrbiting() const
    {
        return View!=EView::Hood && (LastGlance!=FTourLookInput::EGlance::None ||
                                    LookYaw.Value!=0. || LookPitch.Value!=0.);
    }
    void Update(double Dt, const FVector& VelocityMps, double Heading, double YawRateDeg, double Kerb,
                const FTourLookInput& Look={});
    static double KerbAt(double Station, double SignedOffset, double HalfWidth);

private:
    struct FSpring
    {
        double Value=0., Rate=0.;
        double Advance(double Target, double Frequency, double Dt);
    };
    FSpring Speed, Surge, Sway, YawLag, Rumble;
    FSpring LookYaw, LookPitch;
    FTourLookInput::EGlance LastGlance=FTourLookInput::EGlance::None;
    void ApplyLook(double Dt, const FTourLookInput& Input);
    FVector PreviousVelocity=FVector::ZeroVector;
    double PreviousDt=0., Phase=0.;
};
