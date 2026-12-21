#pragma once
#include "TourRoute.h"

class ATourDriver;
namespace TourDrive
{
struct FManualInput
{
    float Keys=0, Stick=0, Throttle=0, Brake=0;
    float Demand() const
    {
        const float X=FMath::Sign(Stick)*FMath::Max(0.f,(FMath::Abs(Stick)-.11f)/.89f);
        return FMath::Clamp(Keys+X*(.52f+.48f*FMath::Abs(X)),-1.f,1.f);
    }
};

// A short key tap uses less lock than a hold. Unwind faster and integrate
// across zero so reversing lock does not depend on the render step.
inline float ManualSteer(float Current,float Target,float Dt,bool Digital)
{
    constexpr float ReturnRate=11.f, ReverseRate=13.f;
    if (Target==0.f) return Current*FMath::Exp(-ReturnRate*Dt);
    if (Current*Target<0.f)
    {
        const float ToZero=FMath::Loge(1.f-Current/Target)/ReverseRate;
        if (Dt<ToZero) return Target+(Current-Target)*FMath::Exp(-ReverseRate*Dt);
        Dt-=ToZero;
        Current=0.f;
    }
    const float Rate=Digital && FMath::Abs(Target)>FMath::Abs(Current) ? 5.25f : ReturnRate;
    return Target+(Current-Target)*FMath::Exp(-Rate*Dt);
}

struct FBrakeCue
{
    int32 Turn=0;
    bool bRight=false, bBrake=false;
    double TargetKph=0., MarginM=0.;
    void Update(double Station,double Length,double OffsetM,double SpeedMps,double Grip,double Accel);
};

struct FManualLog
{
    TUniquePtr<FArchive> File;
    FTransform At;
    float Pending=0.f;
    double YawRate=0.;
    int32 Hits=0, Resets=0;
    FVector Impact=FVector::ZeroVector;
    double Next=0., LastContact=-1.;
    bool bReplay=false;
    FString Scenario=TEXT("live");
    void Open(bool Replay);
    void Write(const FString& Line,bool Flush);
};

#if WITH_DEV_AUTOMATION_TESTS
struct FManualReplay
{
    FManualInput Held;
    double Start=0., Next=0., Warned=-1., GoalKph=0.;
    int32 Test=0, StartLap=0;
    void Read(ATourDriver& Car,const FProjection& Road,double Time,float Limit,FManualInput& Input);
};
#endif
}
