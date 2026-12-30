#pragma once

#include "CoreMinimal.h"
#include "../Vehicle/Physics/UltraDrive.h"

class ATourDriver;
namespace TourContact { struct FForceLedger; }
namespace TourSlip { struct FWheelSlipVfxAudioState; }

// Real-Time In-Game Physics Debug Telemetry Window (Bot Item 323).
// Read-only presentation of live 960 Hz physics state for the currently focused car
// (Player or Spectated AI). Zero overhead when closed; zero physics side effects.
namespace TourPhysicsDebug
{
    inline constexpr const TCHAR* ToggleKeyLabel = TEXT("F6");
    inline constexpr const TCHAR* ModeKeyLabel = TEXT("F7");
    inline constexpr double RefreshIntervalS = 0.06; // ~16.7 Hz crisp numeric refresh

    // 1920x1080 design-space layout contracts — strictly zero overlap with Standings/PerfOverlay
    // (x=32..300), StartLights/Alerts (y=32..128), Timing/Minimap (x=1528..1888, y=32..368),
    // Weather/Wind footer (x=1528..1888, y=368..396), Single-Slot MFD (x=1584..1888, y=852..1056),
    // Option A Radar (y=904..1076), and the unified Bottom Instrument Strip (x=500..1420, y=904..1056).
    inline constexpr float FullDesignX = 316.f;
    inline constexpr float FullDesignY = 148.f;
    inline constexpr float FullDesignW = 1196.f;
    inline constexpr float FullDesignH = 702.f;

    inline constexpr float CompactDesignX = 1480.f;
    inline constexpr float CompactDesignY = 412.f;
    inline constexpr float CompactDesignW = 408.f;
    inline constexpr float CompactDesignH = 424.f; // 412..836 (16 px clear above MFD Y=852)

    struct FPanelRect
    {
        float X = 0.f;
        float Y = 0.f;
        float W = 0.f;
        float H = 0.f;
        bool bVisible = false;
        bool bCompact = false;
    };

    struct FCornerSnapshot
    {
        double LoadN = 0.;
        double UnsprungLoadN = 0.;
        bool bSupported = false;

        double FxN = 0.;
        double FyN = 0.;
        double FMagN = 0.;

        double MuX = 0.;
        double MuY = 0.;
        double ThermalMuScale = 1.;
        double SurfaceMu = 0.;
        double SurfaceMuScale = 1.;
        int32 SurfaceKind = 0;
        double GripUtilPct = 0.;

        double SlipRatio = 0.;
        double SlipAngleDeg = 0.;
        double AlphaPeakDeg = 7.16;

        bool bThreeZone = false;
        double TempInnerC = 0.;
        double TempMidC = 0.;
        double TempOuterC = 0.;
        double FlashTempC = 0.;
        double CarcassC = 0.;
        double OptLowC = 75.;
        double OptHighC = 105.;
        double PressureBar = 0.;
        double CorneringStiffnessKNPerRad = 0.;
        double GrainPct = 0.;
        double WearPct = 0.;
        double DebrisPct = 0.;

        double TravelMm = 0.;
        double DamperVelMps = 0.;
        double SpringN = 0.;
        double DamperN = 0.;
        double ArbN = 0.;
        double BumpStopN = 0.;
        double CamberDeg = 0.;
        double ToeDeg = 0.;

        double DriveTorqueReqNm = 0.;
        double DriveTorqueDelivNm = 0.;

        double BrakePressureBar = 0.;
        double BrakeTorqueNm = 0.;
        double BrakeFrictionTorqueNm = 0.;
        double BrakeRegenTorqueNm = 0.;
        double RotorSurfaceC = 0.;
        double RotorCoreC = 0.;
        double PadC = 0.;
        double FluidC = 0.;
        double BrakeFade = 1.;
        double AbsScale = 1.;
        int32 AbsValveState = 0; // 0=APP, 1=HLD, 2=DMP
        bool bAbsActive = false;
        bool bLocked = false;
        bool bSpinning = false;

        double AlignTorqueNm = 0.;
    };

    struct FSnapshot
    {
        bool bValid = false;
        bool bIsGT3 = false;
        bool bIsSpectate = false;
        bool bTurbocharged = false;
        int32 FocusCarIndex = 0;
        int32 FocusRank = 1;
        int32 TotalCars = 1;
        FString VehicleName;
        FString VehicleTag;
        FString DriverCode;
        int32 Contacts = 4;
        int32 SolverSubsteps = 1;
        double InnerStepMs = 1.0417;

        // Powertrain & Drivetrain
        int32 Gear = 1;
        int32 PendingGear = 1;
        bool bManualShift = false;
        bool bLimiterActive = false;
        bool bOverRevProtected = false;
        double ShiftCut = 1.;
        double ShiftBlip = 0.;
        double ClutchEngagement = 1.;
        double Rpm = 0.;
        double RedlineRpm = 8600.;
        double EvFrontRpm = 0.;
        double EvRearLeftRpm = 0.;
        double EvRearRightRpm = 0.;
        double TorqueReqNm = 0.;
        double TorqueDelivNm = 0.;
        double PowerKW = 0.;
        double PowerHP = 0.;
        double DcKW = 0.;
        double RegenKW = 0.;
        double TurboBoostNorm = 0.;
        double TurboBoostBar = 0.;
        double LsdLockNm = 0.;
        double EvFrontSplitPct = 0.;
        double EvRearSplitPct = 100.;
        double EvRegenTorqueNm = 0.;
        double EvBatterySocPct = 0.;
        double EvBatteryTempC = 25.;
        double EvThermalDerate = 1.;

        // Aerodynamics & Chassis Kinematics
        double SpeedKph = 0.;
        double AirspeedMps = 0.;
        double AxG = 0.;
        double AyG = 0.;
        double AzG = 0.;
        double DownforceTotalN = 0.;
        double DownforceFrontN = 0.;
        double DownforceRearN = 0.;
        double AeroFrontBalPct = 40.;
        double DragN = 0.;
        double SideForceN = 0.;
        double YawMomentNm = 0.;
        double AeroDraftPct = 0.;
        double LiveCdA = 0.;
        double LiveClA = 0.;
        double RideHeightFrontMm = 100.;
        double RideHeightRearMm = 100.;
        double PitchDeg = 0.;
        double RollDeg = 0.;
        double YawRateDegS = 0.;
        double SideSlipBetaDeg = 0.;
        double AirbrakeDeployPct = 0.;
        double AirbrakeExtraDownN = 0.;
        double AirbrakeExtraDragN = 0.;

        // Brakes aggregate
        double BrakePedalPct = 0.;
        double BrakeEffectivePedalPct = 0.;
        double BrakeMasterFrontBar = 0.;
        double BrakeMasterRearBar = 0.;
        double BrakeBiasFrontPct = 60.;
        double BrakeFadeMin = 1.;
        bool bBrakeWarning = false;

        // Steering & FFB
        double SteerInputNorm = 0.;
        double RoadWheelDeg = 0.;
        double RackRatio = 13.5;
        double FrontAlignMzLeftNm = 0.;
        double FrontAlignMzRightNm = 0.;
        double FrontAlignMzSumNm = 0.;
        double FfbRimTorqueNm = 0.;
        double FfbNormalizedPct = 0.;

        // Assists & Environment
        double Tc1Level = 0.;
        double Tc2Level = 0.;
        double EtcsLevel = 0.;
        double TcCutPct = 0.;
        bool bTcActive = false;
        bool bTcIgnitionCut = false;
        FString AbsLabel;
        bool bAbsActive = false;
        double AbsIntensityPct = 0.;
        double EscLevel = 0.;
        double EscYawMomentNm = 0.;
        bool bEscActive = false;
        double GripScale = 1.;
        double WetnessPct = 0.;
        double MaxDebrisPct = 0.;

        FCornerSnapshot Corner[4];
    };

    struct FOverlayState
    {
        bool bOpen = false;
        bool bCompact = false;
        double RefreshAccumS = 0.;
        int32 LastFocusCarIndex = INDEX_NONE;
        uint64 ExtractCount = 0;
        FSnapshot Snapshot;

        // Instantaneous peak/status latches across 60 ms text refresh intervals so brief
        // 20 ms TC ignition cuts or ABS valve dumps are never missed.
        bool bLatchedAbsActive = false;
        bool bLatchedTcActive = false;
        bool bLatchedEscActive = false;
        bool bLatchedLimiter = false;
        double LatchedMaxUtilPct = 0.;

        void Reset() { *this = FOverlayState{}; }
    };

    UNREALTOUR_API FPanelRect ComputePanelRect(
        float VirtualW, float VirtualH,
        bool bOpen, bool bCompact,
        bool bInMenu, bool bSettingsOpen, bool bInspect);

    UNREALTOUR_API FSnapshot ExtractSnapshotFromRaw(
        const TourUltra::FOutput& Powertrain,
        const TourUltra::FVehicleState& TireState,
        const TourUltra::FBattery& Battery,
        const TourUltra::FContact (&Patches)[4],
        const TourContact::FForceLedger* Ledger,
        const TourSlip::FWheelSlipVfxAudioState* SlipStates,
        const FQuat& CarRot,
        const FVector& VelMps,
        const FVector& AngVelRad,
        double SteerInput,
        double RoadWheelDeg,
        double RackRatio,
        double ThrottleIn,
        double BrakeIn,
        double GripScale,
        double FfbNmFallback,
        double FfbNormFallback,
        double HudLongGFallback,
        double HudLatGFallback,
        int32 Contacts,
        int32 SolverSubsteps,
        double InnerStepMs,
        const FString& VehicleName,
        const FString& VehicleTag,
        const FString& DriverCode,
        bool bIsSpectate,
        int32 FocusCarIndex,
        int32 FocusRank,
        int32 TotalCars);

    UNREALTOUR_API FSnapshot ExtractSnapshot(const ATourDriver& FocusCar, const ATourDriver* SessionOwner = nullptr);
    UNREALTOUR_API void UpdateOverlayState(FOverlayState& State, double Dt, const ATourDriver& OwnerCar, bool bForceRefresh = false);
    UNREALTOUR_API bool ToggleOpen(FOverlayState& State);
    UNREALTOUR_API bool ToggleCompact(FOverlayState& State);

    UNREALTOUR_API const TCHAR* SurfaceShortTag(int32 SurfaceKind);
    UNREALTOUR_API const TCHAR* AbsValveShortTag(int32 ValveState);
    UNREALTOUR_API bool ValidateSnapshotFinite(const FSnapshot& S, FString* OutError = nullptr);
}
