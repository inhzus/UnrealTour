#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "TourRoute.h"
#include "TourSettings.h"
#include "TourStartSequence.h"
#include "Vehicle/TourVehicleTypes.h"
#include "TourDisplay.generated.h"

class ATourDriver;
namespace TourDrive { struct FBrakeCue; }
namespace TourRaceRules { struct FStewardEvent; }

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
    BrakeResponding = 4,
    BrakeOptimal = 5
};

enum class ETourHudAlertKind : uint8
{
    None = 0,
    WrongWay = 1,
    BrakeFade = 2,
    BrakeTemp = 3,
    TrackLimitPenalty = 4,
    FinalLap = 5,
    TrackLimitWarning = 6,
    WheelLock = 7,
    Recovery = 8,
    LapInvalid = 9,
    OffTrackNoGain = 10
};

enum class ETourHudAlertTone : uint8
{
    Caution = 0,  // Amber (#FFB44B)
    Critical = 1, // Red (#FF494E)
    Lime = 2,     // Lime (#CAFF45)
    Neutral = 3   // Mist / Ice (#5CD7FF / #F5F8FB)
};

struct FTourHudAlert
{
    ETourHudAlertKind Kind = ETourHudAlertKind::None;
    FString Text;
    ETourHudAlertTone Tone = ETourHudAlertTone::Caution;
    bool bCritical = false;
    bool bBlackWhiteFlag = false;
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
        double FlashTempC = 0.;
        double DisplayTempC = 0.;
        int32 DisplayTempIntC = 0;
        double TextRefreshAccumS = 0.;
        double OptimalLowC = 75.;
        double OptimalHighC = 105.;
        double Wear = 0.;
        bool bThreeZone = false;
        bool bThermalValid = false;
        bool bFlashValid = false;
        bool bTempSeeded = false;
        bool bWearActive = false;
        bool bDamaged = false;
        bool bValid = false;

        void UpdateThermalDisplay(double Dt, bool bThermalEnabled, bool bUseThreeZone,
            double InInnerC, double InMidC, double InOuterC,
            double InFlashC, bool bInFlashValid,
            double InOptLowC, double InOptHighC);
        void ResetThermalHistory();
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
    ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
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
    int32 AssistPreset=0, AbsMode=3, LaunchStage=0;
    double AssistDriveCut=0., AssistEscYawNm=0., AssistVectorBias=0., AssistLaunchScale=1.;
    // P1/P2/P4 read-only electronics & assists HUD telemetry contract (Item 169 -> Item 170):
    int32 AbsModeIndex = 3;                    // Monotonic EAbsMode: 0=Off, 1=Competition, 2=Weak, 3=Default, 4=Strong
    FString AbsLabel = TEXT("DEFAULT");        // Short badge label: OFF / COMP / WEAK / DEFAULT / STRONG
    bool bAbsActive = false;                   // True while ABS is modulating brake pressure on any corner
    double AbsIntensity = 0.;                  // 0..1 instantaneous ABS modulation intensity
    double Tc1Level = 0.;                      // 0..1 GT3 TC1 trigger setting (0 on EV SU7 Ultra)
    double Tc2Level = 0.;                      // 0..1 GT3 TC2 ignition-cut severity setting (0 on EV SU7 Ultra)
    double EtcsLevel = 0.;                     // 0..1 SU7 Ultra eTCS setting (0 on ICE GT3)
    bool bTcActive = false;                    // True while TC1/TC2 or eTCS is cutting torque
    bool bTcIgnitionCutPulse = false;          // True during discrete 15-25 ms GT3 V10 ignition-cut pulse (false on EV)
    double TcIntensity = 0.;                   // 0..1 instantaneous TC cut intensity
    double EscLevel = 0.;                      // 0..1 active ESC level (0 default on GT3, 0.35 default on SU7)
    bool bEscActive = false;                   // True while ESC is requesting corrective yaw moment
    bool bTorqueVectoringSupported = false;    // True on dual-rear-motor EV SU7 Ultra, false on RWD GT3
    double TorqueVectoringLevel = 0.;          // 0..1 active torque vectoring level on SU7 Ultra (0 on GT3)
    bool bLaunchControlActive = false;         // True while Launch Control staging or ramp is active
    // V3 3-state ABS/TCS intervention & 120 ms exit hold (never merges ESC/DriveCut into TCS).
    ETourAidState AbsState = ETourAidState::Off;
    ETourAidState TcState = ETourAidState::Off;
    double AbsHoldTimerS = 0., TcHoldTimerS = 0.;
    // Unified HUD alert timers: 150 ms wheel-lock exit hold, 2.5 s rising-edge LAP INVALID alert.
    double WheelLockHoldTimerS = 0.;
    double LapInvalidAlertTimerS = 0.;
    bool bPrevLapValid = true;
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
    void UpdateAlertTimers(double Dt, bool bWheelLockedRaw, bool bLapValid, double LapElapsedS);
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

struct FTourHudRect
{
    float X = 0.f, Y = 0.f, W = 0.f, H = 0.f;
    bool bVisible = false;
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
    // Unified In-Race HUD Frame Contract (Item 166/167).
    // Design canvas is 1920x1080; existing 1600x900 Slate root takes design values * 5/6 before ScaleToFit.
    inline constexpr float SafeFrameW = 1600.f;
    inline constexpr float SafeFrameH = 900.f;
    inline constexpr float DesignRefW = 1920.f;
    inline constexpr float DesignRefH = 1080.f;
    inline constexpr float DesignToSlate = SafeFrameW / DesignRefW; // 5/6

    // Left rail: Order (max 8 rows), optional flush Auto/Spectate footer, optional F3 PerfOverlay.
    inline constexpr float LeftRailDesignX = 36.f;
    inline constexpr float LeftRailDesignTopY = 36.f;
    inline constexpr float LeftRailDesignW = 258.f;
    inline constexpr float LeftRailDesignGap = 6.f;
    inline constexpr float OrderHeaderDesignH = 36.f;
    inline constexpr float OrderRowDesignH = 36.f;
    inline constexpr int32 MaxOrderRows = 8;
    inline constexpr float LeftFooterDesignH = 42.f;
    inline constexpr float SpectatePrevDesignW = 48.f;
    inline constexpr float SpectateExitDesignW = 162.f;
    inline constexpr float SpectateNextDesignW = 48.f;
    inline constexpr float PerfCompactDesignH = 36.f;
    inline constexpr float PerfDetailedDesignH = 96.f;

    inline constexpr float LeftRailX = LeftRailDesignX * DesignToSlate;           // 30.f
    inline constexpr float LeftRailTopY = LeftRailDesignTopY * DesignToSlate;     // 30.f
    inline constexpr float LeftRailW = LeftRailDesignW * DesignToSlate;           // 215.f
    inline constexpr float LeftRailGap = LeftRailDesignGap * DesignToSlate;       // 5.f
    inline constexpr float OrderHeaderH = OrderHeaderDesignH * DesignToSlate;     // 30.f
    inline constexpr float OrderRowH = OrderRowDesignH * DesignToSlate;           // 30.f
    inline constexpr float LeftFooterH = LeftFooterDesignH * DesignToSlate;       // 35.f
    inline constexpr float SpectatePrevW = SpectatePrevDesignW * DesignToSlate;   // 40.f
    inline constexpr float SpectateExitW = SpectateExitDesignW * DesignToSlate;   // 135.f
    inline constexpr float SpectateNextW = SpectateNextDesignW * DesignToSlate;   // 40.f
    inline constexpr float CompactW = LeftRailW;                                  // 215.f
    inline constexpr float CompactH = PerfCompactDesignH * DesignToSlate;         // 30.f
    inline constexpr float DetailedW = LeftRailW;                                 // 215.f
    inline constexpr float DetailedH = PerfDetailedDesignH * DesignToSlate;       // 80.f

    // Right rail: Timing and live Circuit Minimap.
    inline constexpr float TimingDesignX = 1536.f;
    inline constexpr float TimingDesignY = 36.f;
    inline constexpr float TimingDesignW = 348.f;
    inline constexpr float TimingDesignH = 114.f;
    inline constexpr float TimingX = TimingDesignX * DesignToSlate;               // 1280.f
    inline constexpr float TimingY = TimingDesignY * DesignToSlate;               // 30.f
    inline constexpr float TimingW = TimingDesignW * DesignToSlate;               // 290.f
    inline constexpr float TimingH = TimingDesignH * DesignToSlate;               // 95.f

    inline constexpr float MinimapDesignX = 1596.f;
    inline constexpr float MinimapDesignY = 162.f;
    inline constexpr float MinimapDesignW = 288.f;
    inline constexpr float MinimapDesignH = 198.f;
    inline constexpr float MinimapX = MinimapDesignX * DesignToSlate;             // 1330.f
    inline constexpr float MinimapY = MinimapDesignY * DesignToSlate;             // 135.f
    inline constexpr float MinimapW = MinimapDesignW * DesignToSlate;             // 240.f
    inline constexpr float MinimapH = MinimapDesignH * DesignToSlate;             // 165.f

    // Upper center: Five-Red-Lights gantry and single priority alert slot.
    inline constexpr float StartLightsDesignX = 750.f;
    inline constexpr float StartLightsDesignY = 36.f;
    inline constexpr float StartLightsDesignW = 420.f;
    inline constexpr float StartLightsDesignH = 96.f;
    inline constexpr float StartLightsX = StartLightsDesignX * DesignToSlate;     // 625.f
    inline constexpr float StartLightsY = StartLightsDesignY * DesignToSlate;     // 30.f
    inline constexpr float StartLightsW = StartLightsDesignW * DesignToSlate;     // 350.f
    inline constexpr float StartLightsH = StartLightsDesignH * DesignToSlate;     // 80.f

    inline constexpr float AlertDesignX = 816.f;
    inline constexpr float AlertDesignY = 144.f;
    inline constexpr float AlertDesignW = 288.f;
    inline constexpr float AlertDesignMaxW = 440.f;
    inline constexpr float AlertDesignH = 42.f;
    inline constexpr float AlertBannerX = AlertDesignX * DesignToSlate;           // 680.f
    inline constexpr float AlertBannerY = AlertDesignY * DesignToSlate;           // 120.f
    inline constexpr float AlertBannerW = AlertDesignW * DesignToSlate;           // 240.f
    inline constexpr float AlertBannerH = AlertDesignH * DesignToSlate;           // 35.f

    // Upper-center Checkered Flag Finish Banner (1.8 s post-finish live cooldown cruise).
    inline constexpr float CheckeredBannerDesignW = 460.f;
    inline constexpr float CheckeredBannerDesignH = 68.f;
    inline constexpr float CheckeredBannerDesignX = (DesignRefW - CheckeredBannerDesignW) * 0.5f; // 730.f
    inline constexpr float CheckeredBannerDesignY = 76.f;
    inline constexpr float CheckeredBannerX = CheckeredBannerDesignX * DesignToSlate;
    inline constexpr float CheckeredBannerY = CheckeredBannerDesignY * DesignToSlate;
    inline constexpr float CheckeredBannerW = CheckeredBannerDesignW * DesignToSlate;
    inline constexpr float CheckeredBannerH = CheckeredBannerDesignH * DesignToSlate;

    // Bottom glass tri-panel strip (768x126 @ 1080p, 27px bottom margin -> 640x105 @ 1600x900).
    inline constexpr float StripDesignX = 576.f;
    inline constexpr float StripDesignY = 927.f;
    inline constexpr float StripDesignW = 768.f;
    inline constexpr float StripDesignH = 126.f;
    inline constexpr float StripDesignBottomMargin = 27.f;
    inline constexpr float StripSpeedCenterDesignX = StripDesignX + 0.5f * StripDesignW; // 960.f (local 384.f)
    inline constexpr float StripX = StripDesignX * DesignToSlate;                 // 480.f
    inline constexpr float StripY = StripDesignY * DesignToSlate;                 // 772.5f
    inline constexpr float StripW = StripDesignW * DesignToSlate;                 // 640.f
    inline constexpr float StripH = StripDesignH * DesignToSlate;                 // 105.f
    inline constexpr float LeftWingW = 200.f * DesignToSlate;                     // 166.6667f
    inline constexpr float CenterClusterW = 368.f * DesignToSlate;                // 306.6667f
    inline constexpr float RightWingW = 200.f * DesignToSlate;                    // 166.6667f
    inline constexpr float CenterClusterX = StripX + LeftWingW;                   // 646.6667f
    inline constexpr float RightWingX = CenterClusterX + CenterClusterW;          // 953.3333f

    UNREALTOUR_API void ComputeOrderWindow(
        int32 TotalRows, int32 FocusRowIndex, int32& OutStartIndex, int32& OutDisplayCount);

    UNREALTOUR_API FTourHudRect ComputeOrderRect(
        bool bHudVisible, bool bMultiCar, int32 TotalRows,
        bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API FTourHudRect ComputeLeftFooterRect(
        bool bHudVisible, bool bMultiCar, int32 TotalRows, bool bFooterVisible,
        bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API FTourPerfOverlayRect ComputePerfOverlayRect(
        float VirtualW, float VirtualH,
        TourSettings::EPerfOverlayMode Mode,
        bool bHudVisible, bool bMultiCar, bool bInMenu, bool bSettingsOpen, bool bInspect,
        int32 TotalOrderRows = -1, bool bFooterVisible = false);

    UNREALTOUR_API FTourStartLightsRect ComputeStartLightsRect(
        float VirtualW, float VirtualH,
        TourStart::ETourStartPhase Phase,
        bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API FTourHudStripRect ComputeInstrumentStripRect(
        float VirtualW, float VirtualH,
        bool bHudVisible, bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API TourSettings::EPerfOverlayMode NextPerfOverlayMode(TourSettings::EPerfOverlayMode Current);

    struct FTourTimingRow3Layout
    {
        FTourHudRect BestLabelRect;
        FTourHudRect BestValueRect;
        FTourHudRect RightBadgeRect;
        FString RightBadgeText;
        bool bShowPenalty = false;
        bool bShowNextLapInvalid = false;
    };

    struct FTourStandingsPenaltyLayout
    {
        FTourHudRect DriverCodeRect;
        FTourHudRect PenaltyPillRect;
        FTourHudRect GapRect;
        FString PenaltyText;
        bool bShowPenalty = false;
    };

    UNREALTOUR_API FTourHudRect ComputeCheckeredBannerRect(
        bool bHudVisible, bool bCheckeredBannerActive,
        bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API FTourTimingRow3Layout ComputeTimingRow3Layout(
        double TotalPenaltyS, bool bQualifyingMode, bool bNextLapInvalid);

    UNREALTOUR_API FTourStandingsPenaltyLayout ComputeStandingsRowPenaltyLayout(
        float RowY, double TotalPenaltyS);

    // Pure display derivation helpers (zero side effects; shared by renderer & unit tests).
    UNREALTOUR_API FTourHudAlert EvaluateActiveAlert(
        bool bWrongWay, bool bIsGT3, bool bStale,
        double BrakeFadeMin, bool bBrakeWarning,
        bool bWheelLockHeld, bool bRecovering,
        bool bLapInvalidAlertActive,
        bool bQualifyingMode = true,
        bool bFinalLapBannerActive = false,
        const TourRaceRules::FStewardEvent* StewardEvent = nullptr);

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

    UNREALTOUR_API float ComputeBrakePrepareProgress(
        const TourDrive::FBrakeCue& Cue,
        double SpeedKph);

    UNREALTOUR_API FString FormatSignedMarginM(double MarginM);
    UNREALTOUR_API FString FormatSignedSteerDeg(double SteerDeg);

    // Bottom Race HUD v4 (Item 273) exact sRGB -> linear color contract & invariant-English formatters.
    struct FTourHudV4Palette
    {
        FLinearColor NormalBg;      // #101820 (16, 24, 32, 255) — also load midpoint tick
        FLinearColor PrepareBg;     // #92343C (146, 52, 60, 255)
        FLinearColor BrakeBg;       // #570F1B (87, 15, 27, 255)
        FLinearColor BrakeCell;     // #DA2238 (218, 34, 56, 255)
        FLinearColor Primary;       // #FFFFFF (255, 255, 255, 255)
        FLinearColor Secondary;     // #CED6DF (206, 214, 223, 255)
        FLinearColor Lime;          // #CEFA52 (206, 250, 82, 255) — Gear / G dot / rail
        FLinearColor Cyan;          // #60DCFA (96, 220, 250, 255) — EV power / cool tyre
        FLinearColor Amber;         // #FFC15B (255, 193, 91, 255) — Rail warning / ABS intensity
        FLinearColor Red;           // #FF525C (255, 82, 92, 255) — Brake pedal / redline
        FLinearColor Green;         // #45E3AF (69, 227, 175, 255) — Throttle / regen
        FLinearColor AbsActiveBg;   // #875218 (135, 82, 24, 255)
        FLinearColor RuleTrack;     // #FFFFFF38 (255, 255, 255, 56) — Tracks / rules / assist beds
        FLinearColor GRings;        // #FFFFFF66 (255, 255, 255, 102)
        FLinearColor CueBed;        // #00000038 (0, 0, 0, 56) — Cue bed / prepare inset
    };

    UNREALTOUR_API FTourHudV4Palette GetHudV4Palette();
    UNREALTOUR_API FLinearColor SelectHudV4BackgroundColor(ETourBrakeCuePhase Phase);
    UNREALTOUR_API FString FormatV4TurnNumber(int32 Turn);
    UNREALTOUR_API FString FormatV4PrepareAction(double MarginM);
    UNREALTOUR_API FString FormatV4TargetKph(double TargetKph);
    UNREALTOUR_API FString FormatV4NextGear(int32 SuggestedGear);

    // Localized player-facing HUD prompts, banners, and compact section labels (Item 213 / 232).
    // Standard motorsport units/abbreviations (ABS, TC, eTCS, TV, ESP, LC, RPM, KM/H,
    // MAN/AUTO, G, BRK, THR, P1..P8, S1..S3, SU7, HUR, 992, +3.0s, +5.0s, DLSS, TSR, FPS, MS) stay authentic English.
    UNREALTOUR_API FString FormatLapHeader(int32 CurrentLap, int32 TotalLaps = 0);
    UNREALTOUR_API FString FormatPenaltySecondsDetailed(double TotalPenaltyS);
    UNREALTOUR_API FString FormatPenaltySecondsCompact(double TotalPenaltyS);
    UNREALTOUR_API FString FormatCheckeredBannerText(bool bSpectate, int32 Rank);
    UNREALTOUR_API const TCHAR* FinalLapLabel();
    UNREALTOUR_API const TCHAR* NextLapInvalidLabel();
    UNREALTOUR_API const TCHAR* BestLapLabel();
    UNREALTOUR_API const TCHAR* RecoverToTrackActionLabel();
    UNREALTOUR_API const TCHAR* RecoverToTrackHintLabel();
    UNREALTOUR_API const TCHAR* BrakeCueLabel();
    UNREALTOUR_API const TCHAR* OverRevProtectLabel();
    UNREALTOUR_API const TCHAR* StandingsGapLabel();
    UNREALTOUR_API const TCHAR* SpectateModeLabel();
    UNREALTOUR_API const TCHAR* ExitSpectateLabel();
    UNREALTOUR_API const TCHAR* ExitAutoDriveLabel();
    UNREALTOUR_API const TCHAR* StartLightsGoLabel();
}

UCLASS()
class ATourDisplay : public AHUD
{
    GENERATED_BODY()
public:
    virtual void DrawHUD() override;
    virtual void NotifyHitBoxClick(FName BoxName) override;
    static bool HandleSettingsClick(ATourDriver& Car,APlayerController* PC);
    static bool HandlePauseMenuClick(ATourDriver& Car,APlayerController* PC);
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    bool HandleMenuHitBox(FName BoxName);
    bool HandlePauseMenuHitBox(FName BoxName);
private:
    TSharedPtr<class STourRoot> Root;
    TSharedPtr<class SWidget> Layer;
};
