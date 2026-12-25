#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "TourRoute.h"
#include "TourDisplay.generated.h"

class ATourDriver;

// Presentation estimates only. Never feed the gearbox or tire display back into physics.
struct FTourTelemetry
{
    struct FTire
    {
        double Load=0., Heat=0.;
        void Update(double Dt, double LoadRatio, double GripUsed, double SlipRadians);
    };
    FTire Tires[4];
    int32 Gear=0;
    double Rpm=950., LateralG=0., LongitudinalG=0.;
    static constexpr double Redline=8200.;
    // Per-vehicle tach scale for the rev strip (GT3 V10: 8600 rpm).
    double DisplayRedline=8200.;
    int32 Sector=1;
    TOptional<double> Delta;
    // Braking-overhaul HUD summary (read-only presentation of physics telemetry).
    double BrakePressureFrontBar=0., BrakePressureRearBar=0.;
    double BrakePadFrontC=40., BrakeDiscFrontC=40., BrakeFluidC=40., BrakeFadeMin=1.;
    bool bBrakeWarning=false, bBrakeAbs=false, bBrakeAssist=false;
    // Step 3 driver-assist indicators (read-only presentation).
    bool bAssistTc=false, bAssistEsc=false, bAssistLaunch=false, bWheelLocked=false;
    int32 AssistPreset=0, AbsMode=2, LaunchStage=0;
    double AssistDriveCut=0., AssistEscYawNm=0., AssistVectorBias=0., AssistLaunchScale=1.;
    // Step 4 GT3 sequential gearbox/engine state (read-only presentation).
    double ClutchEngagement=1., ShiftCut=1., ShiftBlip=0.;
    bool bLimiterActive=false, bOverRevProtected=false;

    void UpdateGear(double SignedKph, float Throttle);
    void UpdateSplit(const TourDrive::FLap& Lap, double Length);
    void ResetRun();
    void ConfigureSectorFractions(double Sector1Fraction, double Sector2Fraction);
    int32 GetSplitOne() const { return ActiveSplitOne; }
    int32 GetSplitTwo() const { return ActiveSplitTwo; }
    double GetSectorFraction(int32 Index) const { return double(Index == 0 ? ActiveSplitOne : ActiveSplitTwo) / double(Bins); }

    // Default Silverstone sector boundaries (110 m before Brooklands and 50 m after Chapel).
    static constexpr int32 SplitOne=178, SplitTwo=419;
    // Interpolate both laps at the same distance, including the sector boundaries.
    static constexpr int32 Bins=600;
private:
    int32 ActiveSplitOne=SplitOne, ActiveSplitTwo=SplitTwo;
    double Reference[Bins+1]={}, Current[Bins+1]={};
    double PreviousBin=0., PreviousTime=0.;
    int32 Recorded=0, Completed=0;
};

UCLASS()
class ATourDisplay : public AHUD
{
    GENERATED_BODY()
public:
    virtual void DrawHUD() override;
    virtual void NotifyHitBoxClick(FName BoxName) override;
    static bool HandleSettingsClick(ATourDriver& Car,APlayerController* PC);
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    bool HandleMenuHitBox(FName BoxName);
private:
    TSharedPtr<class STourRoot> Root;
    TSharedPtr<class SWidget> Layer;
};
