#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "TourRoute.h"
#include "TourSettings.h"
#include "TourStartSequence.h"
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

struct FTourPerfOverlayRect
{
    float X = 0.f, Y = 0.f, W = 0.f, H = 0.f;
    bool bVisible = false;
};

struct FTourStartLightsRect
{
    float X = 0.f, Y = 0.f, W = 0.f, H = 0.f;
    bool bVisible = false;
};

namespace TourHudLayout
{
    // Stage 2 Slate Broadcast HUD 1600x900 safe-frame constants (shared between renderer & layout tests).
    inline constexpr float SafeFrameW = 1600.f;
    inline constexpr float SafeFrameH = 900.f;
    inline constexpr float TowerX = 48.f;
    inline constexpr float TowerY = 39.f;
    inline constexpr float TowerW = 348.f;
    inline constexpr float TowerH = 58.f;
    inline constexpr float PerfGapX = 10.f;
    inline constexpr float AlertBannerX = 700.f;
    inline constexpr float AlertBannerY = 47.f;
    inline constexpr float AlertBannerW = 200.f;
    inline constexpr float AlertBannerH = 44.f;
    inline constexpr float CompactW = 248.f;
    inline constexpr float CompactH = 40.f;
    inline constexpr float DetailedW = 286.f;
    inline constexpr float DetailedH = 76.f;
    inline constexpr float StartLightsW = 460.f;
    inline constexpr float StartLightsH = 108.f;
    inline constexpr float StartLightsX = (SafeFrameW - StartLightsW) * 0.5f; // 570.f -> [570, 1030]
    inline constexpr float StartLightsY = 128.f;                              // 128.f -> [128, 236]

    UNREALTOUR_API FTourPerfOverlayRect ComputePerfOverlayRect(
        float VirtualW, float VirtualH,
        TourSettings::EPerfOverlayMode Mode,
        bool bHudVisible, bool bMultiCar, bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API FTourStartLightsRect ComputeStartLightsRect(
        float VirtualW, float VirtualH,
        TourStart::ETourStartPhase Phase,
        bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API TourSettings::EPerfOverlayMode NextPerfOverlayMode(TourSettings::EPerfOverlayMode Current);
}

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
