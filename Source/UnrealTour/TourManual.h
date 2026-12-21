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

struct FManualLog
{
    TUniquePtr<FArchive> File;
    int32 Hits=0, Resets=0;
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
    double Start=0., Next=0.;
    int32 Test=0, StartLap=0;
    void Read(ATourDriver& Car,const FProjection& Road,double Time,float Limit,FManualInput& Input);
};
#endif
}
