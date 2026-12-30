#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"
#include "AI/TourAIDriverProfile.h"
#include "TourRoute.h"
#include "TourAtmosphereTypes.h"
#include "TourSettings.h"
#include "TourStartSequence.h"
#include "TourCircuitSignals.h"
#include "Vehicle/TourVehicleTypes.h"
#include "TourDisplay.generated.h"

class ATourDriver;
namespace TourDrive { struct FBrakeCue; }
namespace TourRace { struct FDriverIdentity; }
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

enum class ETourBrakeHeatCueState : uint8
{
    Cool = 0,
    Amber = 1,
    Red = 2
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
    OffTrackNoGain = 10,
    YellowFlag = 11,
    DoubleYellowFlag = 12,
    BlueFlag = 13,
    SlipperySurface = 14,
    GreenFlagClear = 15,
    FastestLap = 16
};

enum class ETourHudAlertTone : uint8
{
    Caution = 0,  // Amber (#FFB44B)
    Critical = 1, // Red (#FF494E)
    Lime = 2,     // Lime (#CAFF45)
    Neutral = 3,  // Mist / Ice (#5CD7FF / #F5F8FB)
    FiaYellow = 4,// FIA Yellow (#F5C400)
    FiaBlue = 5,  // FIA Blue (#3B82F6)
    FiaGreen = 6, // FIA Green (#91CE73)
    FiaPurple = 7 // FIA Fastest Lap Purple (#C084FC)
};

struct FTourHudAlert
{
    ETourHudAlertKind Kind = ETourHudAlertKind::None;
    FString Text;
    ETourHudAlertTone Tone = ETourHudAlertTone::Caution;
    bool bCritical = false;
    bool bBlackWhiteFlag = false;
    TourCircuitSignals::EFiaFlagState FiaFlagIcon = TourCircuitSignals::EFiaFlagState::Off;
    float BlinkPhase01 = TourCircuitSignals::FConfig::BlinkHighValue;
};

struct FTourWeatherRuntimeTelemetry
{
    ETourWeather SelectedPreset             = ETourWeather::Clear;
    ETourResolvedWeatherState CurrentState  = ETourResolvedWeatherState::Clear;
    ETourResolvedWeatherState ForecastState = ETourResolvedWeatherState::Clear;
    ETourWeatherTrend Trend                 = ETourWeatherTrend::Steady;
    ETourTireCompound ActiveCompound        = ETourTireCompound::Slick;
    float RainIntensity                     = 0.f;  // [0..1]
    float TrackWetness                      = 0.f;  // [0..1]
    float WaterDepthMm                      = 0.f;  // [0..12] mm
    float AmbientTempC                      = 25.f;
    float TrackTempC                        = 35.f;
    float SecondsToNextPhase                = -1.f;
    bool bDynamicActive                     = false;
    bool bCompoundMismatch                  = false;
    bool bValid                             = false;
    FVector2f WindWorldMps                  = FVector2f::ZeroVector;
    float WindSpeedMps                      = 0.f;
    float WindGustAlpha                     = 0.f;
    float AirDensityKgM3                    = 1.225f;
    float AltitudeM                         = 0.f;
};

struct FTourDamageTelemetry
{
    uint8 Mode = 0;
    float FrontAero = 0.f;
    float RearAero = 0.f;
    float CornerSusp[4] = {};
    float SteerBiasDeg = 0.f;
    bool bAnyDamaged = false;
    bool bRecovering = false;
};

enum class ETourMfdRow : uint8
{
    BrakeBias = 0,
    TractionControl = 1,
    Abs = 2,
    Count = 3
};

// Physics 1.7 Wave 0 read-only in-race MFD electronics telemetry contract (zero CJK).
struct FTourMfdTelemetry
{
    ETourMfdRow SelectedRow = ETourMfdRow::BrakeBias;
    float BrakeBiasFrontPct = 61.0f;  // Live mechanical front brake bias (%)
    float BrakeBiasBasePct  = 61.0f;  // Vehicle factory baseline front brake bias (%)
    float BrakeBiasDeltaPct = 0.0f;   // Signed offset from factory baseline (%)
    float BrakeBiasMinPct   = 55.0f;  // Per-vehicle safe lower envelope (%)
    float BrakeBiasMaxPct   = 67.0f;  // Per-vehicle safe upper envelope (%)
    int32 TcTierIndex       = 1;      // TourSettings::ETcLevel: 0=Off, 1=Low, 2=Medium, 3=High
    float TcLevel           = 0.25f;  // Live TC1 / eTCS scalar [0..1]
    float Tc2Level          = 0.50f;  // Live GT3 TC2 ignition-cut scalar [0..1] (0 on EV)
    int32 AbsModeIndex      = 3;      // TourBrakeController::EAbsMode: 0=Off..4=Strong
    float ActiveRemainS     = 0.0f;   // Remaining popup visibility hold timer (s)
    float ActiveAlpha       = 0.0f;   // [0..1] smooth fade-out alpha for HUD MFD strip
    bool bVisible           = false;  // True while MFD strip is active
    bool bBrakeBiasEditable = false;  // True on FIA GT3 balance bar, false (read-only bypass) on SU7 EV
    bool bValid             = false;
};

// HUD 2.3B: Per-car continuous full-lap delta & sector timing snapshot owned directly by FTourTelemetry
// (eliminates process-global GContinuousDeltaMap & GContinuousDeltaMutex).
struct FTourContinuousDeltaSnapshot
{
    bool bHasReference = false;
    bool bDeltaValid = false;
    double FullLapDeltaS = 0.0;      // Negative = faster than best/reference lap, Positive = slower
    double ReferenceLapS = 0.0;
    double PredictedLapS = 0.0;
    double LastLapS = 0.0;
    double BestSectorS[3] = {0.0, 0.0, 0.0};
    double RefSectorS[3] = {0.0, 0.0, 0.0};
    double CurrentSectorS[3] = {0.0, 0.0, 0.0};
    int32 LastCompletedSector = 0;   // 1..3 when a sector boundary was recently crossed
    double LastSectorDeltaS = 0.0;
    bool bHasLastSectorDelta = false;
};

struct FTourTelemetry
{
    struct FTire
    {
        double Load=0., Heat=0., Usage=0.;
        bool bUsageValid = false;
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
        double HydroplaneFactor = 0.;
        bool bThreeZone = false;
        bool bThermalValid = false;
        bool bFlashValid = false;
        bool bTempSeeded = false;
        bool bWearActive = false;
        bool bDamaged = false;
        bool bHydroplaneValid = false;
        bool bValid = false;

        void UpdateThermalDisplay(double Dt, bool bThermalEnabled, bool bUseThreeZone,
            double InInnerC, double InMidC, double InOuterC,
            double InFlashC, bool bInFlashValid,
            double InOptLowC, double InOptHighC);
        void ResetThermalHistory();
    };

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
    double BrakePadFrontC=40., BrakeDiscFrontC=40., BrakeDiscRearC=40., BrakeFluidC=40., BrakeFadeMin=1.;
    bool bBrakeDiscFrontValid=false, bBrakeDiscRearValid=false;
    ETourBrakeHeatCueState BrakeHeatFrontState = ETourBrakeHeatCueState::Cool;
    ETourBrakeHeatCueState BrakeHeatRearState = ETourBrakeHeatCueState::Cool;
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
    // Live pedal electronic modulation snapshot (read-only; identical for Player & Spectate focus car).
    double MeanAbsScale=1.;
    double EffectiveBrakeRatio=0.;
    double EffectiveThrottleRatio=0.;
    double ShiftBlipRatio=0.;
    bool bAbsBarActive=false;
    bool bTcBarActive=false;
    int32 PrevDisplayGear = 0;
    double ShiftFlashTimerS = 0.;
    // V3 per-car full-range 2D G-force snapshot (45 ms tau, world-vel diff then yaw unrotate).
    bool bHasValidSample = false;
    bool bHudAccelInit = false;
    double SampleStaleS = 0.;
    double HudClockS = 0.;
    FVector PrevWorldVelMps = FVector::ZeroVector;
    double HudLatG = 0., HudLongG = 0.;
    bool bDualAxisG = false;
    // Wave 0 read-only in-race weather & tire compound HUD telemetry snapshot (zero CJK).
    FTourWeatherRuntimeTelemetry Weather;
    // Physics 1.6 Wave 0 read-only mechanical & aero damage telemetry snapshot.
    FTourDamageTelemetry Damage;
    // Physics 1.7 Wave 0 read-only in-race MFD electronics adjustment snapshot.
    FTourMfdTelemetry Mfd;
    // HUD 2.3B: Per-car continuous full-lap delta & best sector snapshot (session-isolated, reset on ResetRun()).
    FTourContinuousDeltaSnapshot ContinuousDelta;

    bool IsStale() const { return !bHasValidSample || SampleStaleS > 0.25; }
    void UpdateGear(double SignedKph, float Throttle);
    void UpdateSplit(const TourDrive::FLap& Lap, double Length, bool bLightweightSectorOnly = false);
    void UpdateHudAccel(double Dt, const FVector& WorldVelMps, const FVector& Forward);
    void UpdateAidHold(double Dt, bool bAbsArmed, bool bAbsRawActive, bool bTcArmed, bool bTcRawActive);
    void UpdateAlertTimers(double Dt, bool bWheelLockedRaw, bool bLapValid, double LapElapsedS);
    void UpdateShiftFlash(double Dt, bool bIsGT3, int32 DisplayGear);
    void UpdateBrakeHeatHysteresis(bool bStale = false);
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
    // Unified 4 px grid: (32, 32), width 268, header 45, eight 38 px rows, 32 px compact perf footer.
    inline constexpr float LeftRailDesignX = 32.f;
    inline constexpr float LeftRailDesignTopY = 32.f;
    inline constexpr float LeftRailDesignW = 268.f;
    inline constexpr float LeftRailDesignGap = 0.f;
    inline constexpr float OrderHeaderDesignH = 45.f;
    inline constexpr float OrderRowDesignH = 38.f;
    inline constexpr int32 MaxOrderRows = 8;
    inline constexpr float LeftFooterDesignH = 40.f;
    inline constexpr float SpectatePrevDesignW = 48.f;
    inline constexpr float SpectateExitDesignW = 172.f;
    inline constexpr float SpectateNextDesignW = 48.f;
    inline constexpr float PerfCompactDesignH = 32.f;
    inline constexpr float PerfDetailedDesignH = 96.f;

    inline constexpr float LeftRailX = LeftRailDesignX * DesignToSlate;           // 26.6667f
    inline constexpr float LeftRailTopY = LeftRailDesignTopY * DesignToSlate;     // 26.6667f
    inline constexpr float LeftRailW = LeftRailDesignW * DesignToSlate;           // 223.3333f
    inline constexpr float LeftRailGap = LeftRailDesignGap * DesignToSlate;       // 0.f
    inline constexpr float OrderHeaderH = OrderHeaderDesignH * DesignToSlate;     // 37.5f
    inline constexpr float OrderRowH = OrderRowDesignH * DesignToSlate;           // 31.6667f
    inline constexpr float LeftFooterH = LeftFooterDesignH * DesignToSlate;       // 33.3333f
    inline constexpr float SpectatePrevW = SpectatePrevDesignW * DesignToSlate;   // 40.f
    inline constexpr float SpectateExitW = SpectateExitDesignW * DesignToSlate;   // 143.3333f
    inline constexpr float SpectateNextW = SpectateNextDesignW * DesignToSlate;   // 40.f
    inline constexpr float CompactW = LeftRailW;                                  // 223.3333f
    inline constexpr float CompactH = PerfCompactDesignH * DesignToSlate;         // 26.6667f
    inline constexpr float DetailedW = LeftRailW;                                 // 223.3333f
    inline constexpr float DetailedH = PerfDetailedDesignH * DesignToSlate;       // 80.f

    // Right rail: Combined opaque Timing + live Circuit Minimap panel (1528, 32, 360 x 336).
    inline constexpr float TimingDesignX = 1528.f;
    inline constexpr float TimingDesignY = 32.f;
    inline constexpr float TimingDesignW = 360.f;
    inline constexpr float TimingDesignH = 136.f;
    inline constexpr float TimingX = TimingDesignX * DesignToSlate;               // 1273.3333f
    inline constexpr float TimingY = TimingDesignY * DesignToSlate;               // 26.6667f
    inline constexpr float TimingW = TimingDesignW * DesignToSlate;               // 300.f
    inline constexpr float TimingH = TimingDesignH * DesignToSlate;               // 113.3333f

    inline constexpr float MinimapDesignX = 1528.f;
    inline constexpr float MinimapDesignY = 168.f;
    inline constexpr float MinimapDesignW = 360.f;
    inline constexpr float MinimapDesignH = 200.f;
    inline constexpr float MinimapX = MinimapDesignX * DesignToSlate;             // 1273.3333f
    inline constexpr float MinimapY = MinimapDesignY * DesignToSlate;             // 140.f
    inline constexpr float MinimapW = MinimapDesignW * DesignToSlate;             // 300.f
    inline constexpr float MinimapH = MinimapDesignH * DesignToSlate;             // 166.6667f

    // Upper center: Five-Red-Lights gantry (750, 32, 420 x 96) and mutually exclusive single priority banner (770, 70, 380 x 56).
    inline constexpr float StartLightsDesignX = 750.f;
    inline constexpr float StartLightsDesignY = 32.f;
    inline constexpr float StartLightsDesignW = 420.f;
    inline constexpr float StartLightsDesignH = 96.f;
    inline constexpr float StartLightsX = StartLightsDesignX * DesignToSlate;     // 625.f
    inline constexpr float StartLightsY = StartLightsDesignY * DesignToSlate;     // 26.6667f
    inline constexpr float StartLightsW = StartLightsDesignW * DesignToSlate;     // 350.f
    inline constexpr float StartLightsH = StartLightsDesignH * DesignToSlate;     // 80.f

    inline constexpr float AlertDesignX = 770.f;
    inline constexpr float AlertDesignY = 70.f;
    inline constexpr float AlertDesignW = 380.f;
    inline constexpr float AlertDesignMaxW = 500.f;
    inline constexpr float AlertDesignH = 56.f;
    inline constexpr float AlertBannerX = AlertDesignX * DesignToSlate;           // 641.6667f
    inline constexpr float AlertBannerY = AlertDesignY * DesignToSlate;           // 58.3333f
    inline constexpr float AlertBannerW = AlertDesignW * DesignToSlate;           // 316.6667f
    inline constexpr float AlertBannerH = AlertDesignH * DesignToSlate;           // 46.6667f

    // Upper-center Checkered Flag Finish Banner (replaces warning at the same 380 x 56 nominal slot for 1.8 s).
    inline constexpr float CheckeredBannerDesignW = 380.f;
    inline constexpr float CheckeredBannerDesignH = 56.f;
    inline constexpr float CheckeredBannerDesignX = (DesignRefW - CheckeredBannerDesignW) * 0.5f; // 770.f
    inline constexpr float CheckeredBannerDesignY = 70.f;
    inline constexpr float CheckeredBannerX = CheckeredBannerDesignX * DesignToSlate;
    inline constexpr float CheckeredBannerY = CheckeredBannerDesignY * DesignToSlate;
    inline constexpr float CheckeredBannerW = CheckeredBannerDesignW * DesignToSlate;
    inline constexpr float CheckeredBannerH = CheckeredBannerDesignH * DesignToSlate;

    // Bottom unified opaque instrument strip (920 x 152 @ 1080p, 24 px bottom clearance -> 500, 904).
    inline constexpr float StripDesignX = 500.f;
    inline constexpr float StripDesignY = 904.f;
    inline constexpr float StripDesignW = 920.f;
    inline constexpr float StripDesignH = 152.f;
    inline constexpr float StripDesignBottomMargin = 24.f;
    inline constexpr float StripSpeedCenterDesignX = StripDesignX + 0.5f * StripDesignW; // 960.f (local 460.f)
    inline constexpr float StripX = StripDesignX * DesignToSlate;                 // 416.6667f
    inline constexpr float StripY = StripDesignY * DesignToSlate;                 // 753.3333f
    inline constexpr float StripW = StripDesignW * DesignToSlate;                 // 766.6667f
    inline constexpr float StripH = StripDesignH * DesignToSlate;                 // 126.6667f
    inline constexpr float LeftWingW = 232.f * DesignToSlate;                     // 193.3333f
    inline constexpr float CenterClusterW = 456.f * DesignToSlate;                // 380.f
    inline constexpr float RightWingW = 232.f * DesignToSlate;                    // 193.3333f
    inline constexpr float CenterClusterX = StripX + LeftWingW;                   // 610.f
    inline constexpr float RightWingX = CenterClusterX + CenterClusterW;          // 990.f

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

    struct FTourFastestLapToast
    {
        static constexpr float DisplayDurationS = 2.2f; // s, non-blocking overall fastest-lap toast
        bool bActive = false;
        int32 HolderCarIndex = INDEX_NONE;
        FString DriverCode; // 100% English 3-letter broadcast code
        double LapTimeS = 0.0;
        float RemainingS = 0.f;

        void Reset()
        {
            bActive = false;
            HolderCarIndex = INDEX_NONE;
            DriverCode.Reset();
            LapTimeS = 0.0;
            RemainingS = 0.f;
        }

        void Trigger(int32 InCarIndex, const FString& InDriverCode, double InLapTimeS)
        {
            bActive = true;
            HolderCarIndex = InCarIndex;
            DriverCode = InDriverCode;
            LapTimeS = InLapTimeS;
            RemainingS = DisplayDurationS;
        }

        void Step(float Dt)
        {
            if (!bActive) return;
            const float SafeDt = (FMath::IsFinite(Dt) && Dt > 0.f) ? FMath::Min(Dt, 0.25f) : 0.f;
            RemainingS = FMath::Max(0.f, RemainingS - SafeDt);
            if (RemainingS <= 0.f)
            {
                bActive = false;
            }
        }
    };

    inline constexpr double BrakeFadeAlertThreshold = 0.95; // dimensionless, PadFadeMin below which BRAKE FADE triggers (GT3 & EV)
    inline constexpr double HydroplaneWarnThreshold = 0.08; // dimensionless, matches TourBrakeSurface::Constants::HydroplaneWarnFactor
    // HUD 2.2B: Owner-approved pre-fade axle brake heat thresholds with 15 C anti-flicker hysteresis deadband.
    inline constexpr double BrakeHeatAmberEnterC = 480.0; // C, warm rotor advisory enter (matches MFD HOT)
    inline constexpr double BrakeHeatAmberExitC  = 465.0; // C, warm rotor advisory exit (15 C deadband)
    inline constexpr double BrakeHeatRedEnterC   = 600.0; // C, early-hot red mark enter (owner-approved)
    inline constexpr double BrakeHeatRedExitC    = 585.0; // C, early-hot red mark exit (15 C deadband)
    inline constexpr double BrakeHeatHysteresisDeadbandC = 15.0;

    UNREALTOUR_API ETourBrakeHeatCueState StepBrakeHeatCueHysteresis(
        ETourBrakeHeatCueState CurrentState,
        double DiscTempC,
        bool bDiscValid,
        bool bStale = false);

    struct FTourTimingRow3Layout
    {
        FTourHudRect BestLabelRect;
        FTourHudRect BestValueRect;
        FTourHudRect RightBadgeRect;
        FString RightBadgeText;
        bool bShowPenalty = false;
        bool bShowNextLapInvalid = false;
        bool bShowTrackLimitStrikes = false;
        bool bFinalStrikeWarning = false;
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
        bool bInMenu, bool bSettingsOpen, bool bInspect,
        bool bStartLightsVisible = false, bool bResultsOpen = false);

    UNREALTOUR_API FTourHudRect ComputeAlertBannerRect(
        bool bHudVisible, bool bAlertActive,
        bool bStartLightsVisible, bool bCheckeredBannerActive, bool bResultsOpen,
        bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API FTourTimingRow3Layout ComputeTimingRow3Layout(
        double TotalPenaltyS, bool bQualifyingMode, bool bNextLapInvalid, int32 TrackLimitWarnings = 0);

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

    // Wave 0 -> Wave 1B -> HUD 2.2A HUD contract: optional live circuit signals & non-blocking Fastest Lap toast.
    UNREALTOUR_API FTourHudAlert EvaluateActiveAlert(
        bool bWrongWay, bool bIsGT3, bool bStale,
        double BrakeFadeMin, bool bBrakeWarning,
        bool bWheelLockHeld, bool bRecovering,
        bool bLapInvalidAlertActive,
        bool bQualifyingMode,
        bool bFinalLapBannerActive,
        const TourRaceRules::FStewardEvent* StewardEvent,
        const TourCircuitSignals::FLiveCircuitSignalSnapshot* LiveSignals,
        const FTourFastestLapToast* FastestLapToast = nullptr);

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

    UNREALTOUR_API FString FormatSignedSteerDeg(double SteerDeg);

    // Full In-Race HUD Visual Overhaul (Item 281) exact sRGB -> linear color contract.
    // Scoped strictly to the in-race HUD (zero cyan/teal/neon; opaque charcoal + amber focus).
    struct FTourHudV4Palette
    {
        FLinearColor NormalBg;      // #151517 (21, 21, 23, 255) — opaque charcoal surface
        FLinearColor HeaderBg;      // #232326 (35, 35, 38, 255) — headers & compact footers
        FLinearColor RuleBorder;    // #414144 (65, 65, 68, 255) — 1 px structural rules
        FLinearColor PedalSocket;   // #090909 (9, 9, 9, 255) — permanent black pedal & light sockets
        FLinearColor PrepareStartBg;// #30171C (48, 23, 28, 255) — Option A Prepare p=0.0 early wine-red
        FLinearColor PrepareMidBg;  // #49141C (73, 20, 28, 255) — Option A Prepare p=0.5 mid wine-red
        FLinearColor PrepareBg;     // #49141C (73, 20, 28, 255) — Option A Prepare midpoint alias
        FLinearColor BrakeBg;       // #620F1B (98, 15, 27, 255) — active braking & Prepare p=1.0 anchor
        FLinearColor BrakeUrgentBg; // #6C101D (108, 16, 29, 255) — late-brake urgent strip fill (M < -8 m)
        FLinearColor BrakeCell;     // #D42230 (212, 34, 48, 255) — active BRAKE center cell
        FLinearColor Primary;       // #FAF9F5 (250, 249, 245, 255) — primary text, white indicators
        FLinearColor Secondary;     // #C1BFB9 (193, 191, 185, 255) — secondary captions & metadata
        FLinearColor PendingSector; // #656568 (101, 101, 104, 255) — pending sector bars
        FLinearColor FocusAmber;    // #FFBD43 (255, 189, 67, 255) — selected row, position, focus dot, shift threshold
        FLinearColor Positive;      // #91CE73 (145, 206, 115, 255) — faster split (-), THR pedal, EV regen
        FLinearColor Caution;       // #FFBC87 (255, 188, 135, 255) — slower split (+), penalties, warnings
        FLinearColor Critical;      // #FF6858 (255, 104, 88, 255) — BRK pedal, critical alerts, redline
        FLinearColor AbsActiveBg;   // #6E4614 (110, 70, 20, 255) — active assist pill bed
        FLinearColor RuleTrack;     // #FFFFFF40 (255, 255, 255, 64) — divider hairlines / inactive rails
        FLinearColor GRings;        // #FFFFFF75 (255, 255, 255, 117) — G-meter rings
        FLinearColor GCrosshair;    // #FFFFFF65 (255, 255, 255, 101) — G-meter crosshair
        FLinearColor CueBed;        // #00000044 (0, 0, 0, 68) — cue bed & prepare inset
        FLinearColor MapRibbon;     // #DEDDD7 (222, 221, 215, 255) — minimap circuit trace
        FLinearColor StartRedLens;  // #E5252A (229, 37, 42, 255) — real start gantry red lens
    };

    UNREALTOUR_API FTourHudV4Palette GetHudV4Palette();
    UNREALTOUR_API FLinearColor SelectHudV4BackgroundColor(ETourBrakeCuePhase Phase, float PrepareProgress = 0.f);
    UNREALTOUR_API FString FormatV4TurnNumber(int32 Turn);
    UNREALTOUR_API FString FormatV4PrepareAction(double MarginM);
    UNREALTOUR_API FString FormatV4TargetKph(double TargetKph);
    UNREALTOUR_API FString FormatV4NextGear(int32 SuggestedGear);

    // Pure live pedal bar electronic modulation contract (GT7 / ACC-style ABS pulse, TCS amber cut, GT3 downshift blip).
    // Shared 1:1 between TourModeDrive (Player & Spectate), TourDisplayInstruments, and unit tests.
    struct FTourPedalModulationInput
    {
        double RawBrakeInput = 0.;
        double RawThrottleInput = 0.;
        double MeanAbsScale = 1.;
        double TcCutFraction = 0.;
        double ShiftBlip = 0.;
        bool bAbsArmed = false;
        bool bAbsActive = false;
        bool bTcArmed = false;
        bool bTcActive = false;
        bool bTcIgnitionCutPulse = false;
        bool bIsGT3 = false;
        bool bStale = false;
    };

    struct FTourPedalModulationView
    {
        float RawBrakeHeight = 0.f;
        float EffectiveBrakeHeight = 0.f;
        float AbsGhostBottom = 0.f;
        float AbsGhostTop = 0.f;
        bool bAbsActive = false;
        bool bShowAbsSplit = false;

        float RawThrottleHeight = 0.f;
        float EffectiveThrottleHeight = 0.f;
        float TcCutBottom = 0.f;
        float TcCutTop = 0.f;
        bool bTcActive = false;
        bool bShowTcCut = false;
        bool bTcIgnitionCutPulse = false;

        float BlipBottom = 0.f;
        float BlipTop = 0.f;
        bool bShowShiftBlip = false;
    };

    UNREALTOUR_API FTourPedalModulationView EvaluatePedalModulationView(const FTourPedalModulationInput& In);

    // In-race driving & spectate HUD labels (strictly English-only regardless of UI menu language).
    // Menus, Settings, Pause, and Post-Race Results remain bilingual via TourLocalization.
    UNREALTOUR_API FString FormatLapHeader(int32 CurrentLap, int32 TotalLaps = 0);
    UNREALTOUR_API FString FormatPenaltySecondsDetailed(double TotalPenaltyS);
    UNREALTOUR_API FString FormatPenaltySecondsCompact(double TotalPenaltyS);
    UNREALTOUR_API FString FormatCheckeredBannerText(bool bSpectate, int32 Rank);
    UNREALTOUR_API const TCHAR* FinalLapLabel();
    UNREALTOUR_API const TCHAR* NextLapInvalidLabel();
    UNREALTOUR_API const TCHAR* BestLapLabel();
    UNREALTOUR_API const TCHAR* RecoverToTrackActionLabel();
    UNREALTOUR_API const TCHAR* BrakeTurnLabel();
    UNREALTOUR_API const TCHAR* BrakeTargetLabel();
    UNREALTOUR_API const TCHAR* BrakeCueLabel();
    UNREALTOUR_API const TCHAR* OverRevProtectLabel();
    UNREALTOUR_API const TCHAR* StandingsGapLabel();
    UNREALTOUR_API const TCHAR* SpectateModeLabel();
    UNREALTOUR_API const TCHAR* ExitSpectateLabel();
    UNREALTOUR_API const TCHAR* ExitAutoDriveLabel();

    // Spectate-only focus driver + AI personality archetype readout (Bot Item 315; zero manual Race HUD clutter).
    inline constexpr float SpectateFocusDesignW = 424.f;
    inline constexpr float SpectateFocusDesignH = 34.f;
    inline constexpr float SpectateFocusDesignX = (DesignRefW - SpectateFocusDesignW) * 0.5f; // 748.f
    inline constexpr float SpectateFocusDesignY = StripDesignY - SpectateFocusDesignH - 8.f; // 862.f

    UNREALTOUR_API FString FormatStandingsDriverCode(const TourRace::FDriverIdentity& Identity);

    UNREALTOUR_API FTourHudRect ComputeSpectateFocusBadgeRect(
        bool bHudVisible, bool bSpectateMode, bool bIsAiView,
        bool bInMenu, bool bSettingsOpen, bool bInspect, bool bResultsOpen = false);
    UNREALTOUR_API FString FormatSpectateFocusDriverName(
        const FString& DisplayName, TourAI::EDriverArchetype Archetype, const FString& DisplayNameZh = FString());
    UNREALTOUR_API FString FormatSpectateFocusArchetypeTag(
        TourAI::EDriverArchetype Archetype, bool bCustomDriverDNA);
    UNREALTOUR_API FString FormatSpectateFocusLine(
        const FString& DisplayName, TourAI::EDriverArchetype Archetype, bool bCustomDriverDNA,
        const FString& DisplayNameZh = FString());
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
