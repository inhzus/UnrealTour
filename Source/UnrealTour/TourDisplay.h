#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "TourRoute.h"
#include "TourSettings.h"
#include "TourStartSequence.h"
#include "TourDisplay.generated.h"

class ATourDriver;
namespace TourDrive { struct FBrakeCue; }

// Presentation estimates only. Never feed the gearbox or tire display back into physics.
enum class ETourAidState : uint8
{
    Off = 0,
    Armed = 1,
    Active = 2
};

enum class ETourBrakeCuePhase : uint8
{
    Idle = 0,
    Advisory = 1,
    Prepare = 2,
    BrakeUrgent = 3,
    BrakeResponding = 4
};

struct FTourTelemetry
{
    struct FTire
    {
        double Load=0., Heat=0.;
        void Update(double Dt, double LoadRatio, double GripUsed, double SlipRadians);
    };
    struct FTireDisplaySnapshot
    {
        double PressureKPa = 0.;
        double TempInnerC = 0.;
        double TempMidC = 0.;
        double TempOuterC = 0.;
        double OptimalLowC = 75.;
        double OptimalHighC = 105.;
        double Wear = 0.;
        bool bThreeZone = false;
        bool bWearActive = false;
        bool bDamaged = false;
        bool bValid = false;
    };
    static constexpr int32 GTrailCapacity = 12;
    static constexpr int32 GPeakCapacity = 30;

    FTire Tires[4];
    FTireDisplaySnapshot TireDisplay[4];
    int32 Gear=0;
    double Rpm=950., LateralG=0., LongitudinalG=0.;
    static constexpr double Redline=8200.;
    // Per-vehicle tach scale for the rev strip (GT3 V10: 8600 rpm).
    double DisplayRedline=8200.;
    double RedlineRpm=8600., UpshiftRpm=8400.;
    // V3 HUD read-only vehicle/drivetrain snapshot (copied per physics frame on GameThread).
    double SignedSpeedKph=0.;
    double SteerDeg=0.;
    double DriveKW=0., DCKW=0., BatterySocPct=0.;
    bool bManualShiftMode=false, bManualShiftHold=false;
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
    // V3 3-state ABS/TCS intervention & 120 ms exit hold (never merges ESC/DriveCut into TCS).
    ETourAidState AbsState = ETourAidState::Off;
    ETourAidState TcState = ETourAidState::Off;
    double AbsHoldTimerS = 0., TcHoldTimerS = 0.;
    // Step 4 GT3 sequential gearbox/engine state (read-only presentation).
    double ClutchEngagement=1., ShiftCut=1., ShiftBlip=0.;
    bool bLimiterActive=false, bOverRevProtected=false;
    int32 PrevDisplayGear = 0;
    double ShiftFlashTimerS = 0.;
    // V3 per-car full-range 2D G-force snapshot (45 ms tau, world-vel diff then yaw unrotate).
    bool bHasValidSample = false;
    bool bHudAccelInit = false;
    double SampleStaleS = 0.;
    double HudClockS = 0.;
    FVector PrevWorldVelMps = FVector::ZeroVector;
    double HudLatG = 0., HudLongG = 0.;
    FVector2D GTrail[GTrailCapacity] = {};
    int32 GTrailCount = 0, GTrailHead = 0;
    double GTrailAccumS = 0.;
    FVector2D GPeakBuf[GPeakCapacity] = {};
    int32 GPeakCount = 0, GPeakHead = 0;
    double GPeakAccumS = 0.;
    FVector2D PeakGVec = FVector2D::ZeroVector;
    bool bDualAxisG = false;

    bool IsStale() const { return !bHasValidSample || SampleStaleS > 0.25; }
    void UpdateGear(double SignedKph, float Throttle);
    void UpdateSplit(const TourDrive::FLap& Lap, double Length);
    void UpdateHudAccel(double Dt, const FVector& WorldVelMps, const FVector& Forward);
    void UpdateAidHold(double Dt, bool bAbsArmed, bool bAbsRawActive, bool bTcArmed, bool bTcRawActive);
    void UpdateShiftFlash(double Dt, bool bIsGT3, int32 DisplayGear);
    void ResetHudVisualHistory();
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

struct FTourHudStripRect
{
    float X = 0.f, Y = 0.f, W = 0.f, H = 0.f;
    float LeftWingX = 0.f, LeftWingW = 0.f;
    float CenterClusterX = 0.f, CenterClusterW = 0.f;
    float RightWingX = 0.f, RightWingW = 0.f;
    bool bVisible = false;
};

namespace TourHudLayout
{
    // Stage 2 Slate Broadcast HUD 1600x900 safe-frame constants (shared between renderer & layout tests).
    inline constexpr float SafeFrameW = 1600.f;
    inline constexpr float SafeFrameH = 900.f;
    inline constexpr float DesignRefW = 1920.f;
    inline constexpr float DesignRefH = 1080.f;
    inline constexpr float DesignToSlate = SafeFrameW / DesignRefW; // 5/6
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

    // HUD V3 Bottom-Center Tri-Panel Strip (768x124 @ 1080p, 28px bottom margin -> 640x103.333 @ 1600x900).
    inline constexpr float StripDesignX = 576.f;
    inline constexpr float StripDesignY = 928.f;
    inline constexpr float StripDesignW = 768.f;
    inline constexpr float StripDesignH = 124.f;
    inline constexpr float StripDesignBottomMargin = 28.f;
    inline constexpr float StripX = StripDesignX * DesignToSlate;           // 480.f
    inline constexpr float StripY = StripDesignY * DesignToSlate;           // 773.3333f
    inline constexpr float StripW = StripDesignW * DesignToSlate;           // 640.f
    inline constexpr float StripH = StripDesignH * DesignToSlate;           // 103.3333f
    inline constexpr float LeftWingW = 200.f * DesignToSlate;               // 166.6667f
    inline constexpr float CenterClusterW = 368.f * DesignToSlate;          // 306.6667f
    inline constexpr float RightWingW = 200.f * DesignToSlate;              // 166.6667f
    inline constexpr float CenterClusterX = StripX + LeftWingW;             // 646.6667f
    inline constexpr float RightWingX = CenterClusterX + CenterClusterW;    // 953.3333f

    // HUD V3 relocated bottom bars & right secondary warnings (1600x900 safe-frame units).
    inline constexpr float DriveBarX = 48.f;
    inline constexpr float DriveBarY = 774.f;
    inline constexpr float DriveBarW = 408.f;
    inline constexpr float DriveBarH = 84.f;

    inline constexpr float SpectateBarX = 492.f;
    inline constexpr float SpectateBarY = 668.f;
    inline constexpr float SpectateBarW = 615.f;
    inline constexpr float SpectateBarH = 84.f;
    inline constexpr float SpectatePrevHitX = 492.f;
    inline constexpr float SpectatePrevHitY = 668.f;
    inline constexpr float SpectatePrevHitW = 120.f;
    inline constexpr float SpectatePrevHitH = 84.f;
    inline constexpr float SpectateNextHitX = 962.f;
    inline constexpr float SpectateNextHitY = 668.f;
    inline constexpr float SpectateNextHitW = 145.f;
    inline constexpr float SpectateNextHitH = 84.f;

    inline constexpr float WarningsBoxX = 1140.f;
    inline constexpr float WarningsBoxY = 774.f;
    inline constexpr float WarningsBoxW = 412.f;
    inline constexpr float WarningsBoxH = 84.f;

    UNREALTOUR_API FTourPerfOverlayRect ComputePerfOverlayRect(
        float VirtualW, float VirtualH,
        TourSettings::EPerfOverlayMode Mode,
        bool bHudVisible, bool bMultiCar, bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API FTourStartLightsRect ComputeStartLightsRect(
        float VirtualW, float VirtualH,
        TourStart::ETourStartPhase Phase,
        bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API FTourHudStripRect ComputeInstrumentStripRect(
        float VirtualW, float VirtualH,
        bool bHudVisible, bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API TourSettings::EPerfOverlayMode NextPerfOverlayMode(TourSettings::EPerfOverlayMode Current);

    // Pure V3 display derivation helpers (zero side effects; shared by renderer & unit tests).
    UNREALTOUR_API int32 ComputeSuggestedTargetGear(
        bool bIsGT3,
        double TargetKph,
        int32 CurrentGear,
        double WheelRadiusM,
        double FinalDrive,
        const double (&GearRatios)[6],
        double RedlineRpm);

    UNREALTOUR_API ETourBrakeCuePhase EvaluateBrakeCuePhase(
        bool bVisible,
        const TourDrive::FBrakeCue& Cue,
        double SpeedKph,
        float BrakeInput,
        bool bAbsActive);

    UNREALTOUR_API FString FormatSignedMarginM(double MarginM);
    UNREALTOUR_API FString FormatPressureBar(double PressureKPa);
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
