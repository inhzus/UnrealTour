#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"
#include "TourDrive.h"
#include "TourMode.generated.h"

class ATourCarBody;
class UBoxComponent;
class UCameraComponent;

UCLASS()
class ATourMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    ATourMode();
    virtual void InitGame(const FString& Map, const FString& Options, FString& Error) override;
    virtual void RestartPlayer(AController* Player) override;
};

UCLASS()
class ATourDriver : public APawn
{
    GENERATED_BODY()
public:
    ATourDriver();
    virtual void BeginPlay() override;
    virtual void Tick(float Dt) override;
    void ReturnToGrid();
    TourDrive::FLap Lap;
    double Speed=0;
    bool bInspect=false;
private:
    UPROPERTY() TObjectPtr<UBoxComponent> Chassis;
    UPROPERTY() TObjectPtr<UCameraComponent> Camera;
    UPROPERTY() TObjectPtr<ATourCarBody> Body;
    float Steer=0, Azimuth=0, Elevation=14, Distance=660;
    float Spin[4]={};
    float Time=0;
    bool bTest=false, bRunning=false;
};

UCLASS()
class ATourDisplay : public AHUD
{
    GENERATED_BODY()
public:
    virtual void DrawHUD() override;
};
