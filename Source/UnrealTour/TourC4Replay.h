#pragma once
#include "CoreMinimal.h"

class ATourDriver;
struct FTourC4Replay
{
    static TSharedPtr<FTourC4Replay> Create(ATourDriver& Driver,const FString& Log);
    virtual void Tick(double Dt)=0;
    virtual void Stop()=0;
    virtual ~FTourC4Replay()=default;
};
