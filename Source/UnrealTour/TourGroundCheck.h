#pragma once
#include "CoreMinimal.h"
#include "Engine/EngineBaseTypes.h"

class ATourDriver;

// Opt-in, deterministic game-world probe. Measure the final rendered transform
// against the original graphics triangles, independently of suspension queries.
struct FTourGroundCheck
{
    explicit FTourGroundCheck(ATourDriver& InCar);
    bool PositionCar(float Dt);
    void Drive(float& Input,float& Pedal,float& Brake) const;
    void Support(int32 I,FVector Point,double Travel);
    void StepResult(int32 I,int32 Count,double Fraction,double Load);
    void Outer(double Dt,double Us,bool Invalid,int32 Substeps,const double* Normal);
    void Measure(UWorld* World,ELevelTick TickType,float Dt);

private:
    struct FFace { FVector A,B,C; };
    TMap<FIntPoint,TArray<FFace>> Cells;
    double Height(FVector Point) const;
    void CheckSampling();
    struct FSample
    {
        double Ground=-999, Load=0, Travel=-12, Visible=-999, Peak=-12, Fraction=0.;
        int32 Count=0;
    };
    FSample Wheels[4];
    ATourDriver& Car;
    FString Directory;
    TUniquePtr<FArchive> Csv;
    int32 Frame=0, Index=-1, Errors=0;
    int32 Crossed=0;
    double Seconds=0;
    TArray<double> Times;
    double Clock=0.,Land[4]={},Ns[4]={};
    bool bShot=false;
};
