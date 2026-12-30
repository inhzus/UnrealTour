#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/GameModeBase.h"
#include "ProceduralMeshComponent.h"
#include "Camera/TourChaseCamera.h"
#include "Camera/TourTvDirector.h"
#include "TourDisplay.h"
#include "TourDrive.h"
#include "TourRoute.h"
#include "TourStartSequence.h"
#include "TourCircuitSignals.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "Vehicle/Physics/TourBrakeModes.h"
#include "Vehicle/Physics/TourHaptics.h"
#include "Vehicle/Physics/TourCollisionModel.h"
#include "Vehicle/Physics/TourWheelSlipTelemetry.h"
#include "Input/TourWheelDevice.h"
#include "TourRacingDriver.h"
#include "AI/TourAIRecoveryController.h"
#include "TourRaceRules.h"
#include "TourRaceSession.h"
#include "TourFinishSequence.h"
#include "TourReplayHook.h"
#include "TourManual.h"
#include "TourAtmosphereTypes.h"
#include "TourSettings.h"
#include "Rendering/TourLookDev.h"
#include "Rendering/TourPerfOverlay.h"
#include "Audio/TourSound.h"
#include "HUD/TourSlatePauseMenu.h"
#include "HUD/TourSlateAIGrid.h"
#include "HUD/TourDisplayRadar.h"
#include "HUD/TourDisplayPhysicsDebug.h"
#include "HUD/TourHudRuntimeState.h"
#include "Menu/TourMenuModel.h"
#include "Mode/TourMenuPrewarmer.h"
#include "Track/TourTrackRegistry.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "TourMode.generated.h"

class APlayerController;
class ATourCarBody;
class ATourMenuStage;
class ATourTrack;
class UBoxComponent;
class UCameraComponent;
class UPhysicalMaterial;
class UTourAudioComponent;
class UTourMenuBgmComponent;

// Pure track-recovery eligibility gate & AI-avoiding recovery target selector (Item 209).
// Zero UObject/World access so on-track protection, off-track/gravel/overturned/stuck
// gating, and multi-car collision-free nudge logic are directly unit-testable.
namespace TourTrackRecovery
{
    enum class EReason : uint8
    {
        None = 0,
        OffTrackCenter = 1,
        OffTrackWheels = 2,
        Overturned = 3,
        StuckBarrier = 4
    };

    // --- HUD Return-to-Track Prompt Anti-Flicker Constants (Item 260) ---
    // Spatial entry gate (beyond asphalt + active painted kerb corridor):
    //   All 4 wheels must clear the racing corridor by at least OffTrackEntryMinWheelMarginCm
    //   (30 cm > 16 cm tire tread half-width -> >= 14 cm clean daylight past the white line/kerb)
    //   AND chassis CG must lie at least OffTrackEntryCenterMarginCm (100 cm = 1.00 m) outside.
    //   Hugging the white line, riding kerbs, or dipping 1-2 wheels over the edge NEVER enters.
    inline constexpr double OffTrackEntryCenterMarginCm   = 100.0; // cm (1.00 m) past asphalt+kerb corridor
    inline constexpr double OffTrackEntryMinWheelMarginCm = 30.0;  // cm (0.30 m) innermost wheel past corridor (> 16 cm tread half)

    // Spatial exit hysteresis gate (return clearly onto track surface):
    //   100 cm spatial deadband on center + >= 2 wheels back on DryAsphalt/Kerb prevents
    //   edge straddling or lateral oscillation from flickering the prompt on/off.
    inline constexpr double OffTrackExitCenterMarginCm    = 0.0;   // cm, center back inside asphalt+kerb corridor
    inline constexpr int32  OffTrackExitMinOnTrackWheels  = 2;     // at least 2 wheels solidly on DryAsphalt or Kerb

    // Overturned & barrier-stuck entry/exit hysteresis thresholds:
    inline constexpr double OverturnedEntryUpZ            = 0.55;  // cos(~56.6 deg) chassis roll/pitch threshold
    inline constexpr double OverturnedExitUpZ             = 0.70;  // cos(~45.6 deg) upright hysteresis margin (+0.15)
    inline constexpr double StuckEntrySpeedMps            = 1.5;   // m/s (5.4 km/h) near-stopped threshold
    inline constexpr double StuckExitSpeedMps             = 2.5;   // m/s (9.0 km/h) moving-freely hysteresis margin
    inline constexpr double StuckEntryHeadingDeg          = 75.0;  // deg, severe track misalignment threshold
    inline constexpr double StuckExitHeadingDeg           = 60.0;  // deg, realigned heading hysteresis margin
    inline constexpr double StuckEntryWallClearanceCm     = 220.0; // cm (2.20 m) pinned-near-barrier threshold
    inline constexpr double StuckExitWallClearanceCm      = 280.0; // cm (2.80 m) clear-of-barrier hysteresis margin

    // Temporal debounce & minimum display hold (seconds):
    //   - Continuous off-track dwell (0.85 s) rejects momentary wide excursions and kerb grazes.
    //   - Continuous overturned/stuck dwell (0.50 s) rejects 1-frame physics spikes while staying prompt.
    //   - Minimum visible hold (0.45 s) + continuous on-track exit debounce (0.25 s) guarantee
    //     zero rapid blinking even under erratic steering across the track boundary.
    inline constexpr double OffTrackEntryDwellS           = 0.85;  // s, continuous genuine off-track required before showing
    inline constexpr double CriticalEntryDwellS           = 0.50;  // s, continuous overturned/stuck required before showing
    inline constexpr double MinVisibleHoldS               = 0.45;  // s, minimum display hold once shown (unless Reset())
    inline constexpr double OnTrackExitDwellS             = 0.25;  // s, continuous clearly-on-track required before hiding
    inline constexpr double MaxPromptStepDtS              = 0.25;  // s, per-tick Dt clamp so frame hitches cannot skip dwell

    struct FEligibilityInput
    {
        double CenterBeyondCm = 0.0;        // Road.Distance - HalfWidth (> 0 outside asphalt)
        int32 CenterSurfaceKind = 0;        // 0=Asphalt, 2=Kerb, 3=Grass, 4=Gravel, 5=PavedRunoff
        int32 GrassOrGravelWheelCount = 0;  // Wheels [0..4] on Grass(3) or Gravel(4)
        bool bAnyDrivenWheelGrassOrGravel = false;
        double ActorUpZ = 1.0;              // GetActorUpVector().Z
        double SpeedMps = 0.0;              // Horizontal speed m/s
        double HeadingErrorDeg = 0.0;       // [0..180] deg between car forward 2D and track tangent
        double DistanceToWallCm = 1.e6;     // Positive clearance from nearest barrier (cm)
        // Track+kerb corridor geometry for HUD Return-to-Track prompt anti-flicker gating (Item 260).
        // <= 0 means inside asphalt or active painted kerb; > 0 means strictly outside both.
        double CenterBeyondCorridorCm = 0.0;   // Center distance past asphalt+active-kerb edge (cm)
        double MinWheelBeyondCorridorCm = 0.0; // Innermost wheel distance past asphalt+active-kerb edge (cm)
        int32 OnTrackWheelCount = 4;           // Wheels [0..4] on DryAsphalt(0) or Kerb(2)
    };

    struct FEligibilityResult
    {
        bool bEligible = false;
        EReason Reason = EReason::None;
    };

    // Pure stateful anti-flicker controller for the in-race HUD Return-to-Track prompt.
    // Cleanly decoupled from manual R/Y hotkey eligibility and FIA track-limits stewarding.
    struct FPromptState
    {
        bool bVisible = false;
        EReason ActiveReason = EReason::None;
        double EntryDwellSeconds = 0.0;
        double VisibleHoldSeconds = 0.0;
        double ExitDwellSeconds = 0.0;

        void Reset()
        {
            bVisible = false;
            ActiveReason = EReason::None;
            EntryDwellSeconds = 0.0;
            VisibleHoldSeconds = 0.0;
            ExitDwellSeconds = 0.0;
        }
    };

    struct FCarTrackSpot
    {
        double StationCm = 0.0;
        double LateralCm = 0.0;
    };

    UNREALTOUR_API FEligibilityResult EvaluateEligibility(const FEligibilityInput& In);
    UNREALTOUR_API FEligibilityResult EvaluatePromptEntryCondition(const FEligibilityInput& In);
    UNREALTOUR_API bool EvaluatePromptExitCondition(const FEligibilityInput& In);
    UNREALTOUR_API bool UpdatePromptState(FPromptState& State, double Dt, const FEligibilityInput& In);
    UNREALTOUR_API FCarTrackSpot SelectSafeRecoverySpot(
        double CurrentStationCm,
        double TrackLengthCm,
        double TrackHalfWidthCm,
        const TArray<FCarTrackSpot>& OccupiedAiSpots);
}

// Physics 1.7 Wave 1A: Pure session-scoped live in-race MFD electronics controller
// (Brake Bias +/-0.5% inside Base +/-6.0% & EBD safety envelope, discrete TC1/TC2, 5-level Bosch M5 ABS).
// Zero INI persistence, zero RebuildSharedBrakePlan() AI replanning, zero 960 Hz inner-loop arithmetic.
namespace TourMfd
{
    inline constexpr double BrakeBiasStepShare     = 0.005; // 0.5% front bias click
    inline constexpr double BrakeBiasMaxDeltaShare = 0.060; // +/-6.0% safe offset around vehicle factory base
    inline constexpr double ActiveHoldDurationS    = 3.50;  // s, HUD MFD strip auto-fade hold after input
    inline constexpr double FadeOutDurationS       = 0.45;  // s, smooth trailing alpha fade window
    inline constexpr double RepeatInitialDelayS    = 0.35;  // s, hold-repeat initial debounce
    inline constexpr double RepeatIntervalS        = 0.14;  // s, hold-repeat throttle interval

    struct FRuntimeState
    {
        ETourMfdRow SelectedRow = ETourMfdRow::BrakeBias;
        ETourVehicleId VehicleId = ETourVehicleId::Su7Ultra;
        double BaseFrontShare = TourBrakeHardware::Constants::DefaultFrontShare;
        double MinFrontShare  = TourBrakeHardware::Constants::DefaultEbdMinShare;
        double MaxFrontShare  = TourBrakeHardware::Constants::DefaultEbdMaxShare;
        double LiveFrontShare = TourBrakeHardware::Constants::DefaultFrontShare;
        TourSettings::ETcLevel LiveTcTier = TourSettings::ETcLevel::Low;
        TourBrakeController::EAbsMode LiveAbsMode = TourBrakeController::EAbsMode::Default;
        double ActiveRemainS = 0.0;
        double RepeatCooldownS = 0.0;
        int32 LastHeldAdjustDir = 0;
        bool bBrakeBiasEditable = false;
        bool bDirtyBias = false;
        bool bDirtyTc = false;
        bool bDirtyAbs = false;
        bool bInitialized = false;
        // Snapshot of persistent Settings at last sync so explicit F1 Settings Apply&Save edits
        // seamlessly resync the session MFD without touching Mode/TourModeSettings.cpp.
        double SyncedSettingsTcLevel = 0.25;
        FString SyncedSettingsAbsMode = TEXT("default");
        bool bSyncedSettingsAbs = true;

        void Reset() { *this = FRuntimeState{}; }
    };

    UNREALTOUR_API void InitFromVehicleState(
        FRuntimeState& State,
        const TourUltra::FVehicleState& VehicleState,
        const TourSettings::FTourSettings& Settings);

    UNREALTOUR_API void SyncFromSettingsIfChanged(
        FRuntimeState& State,
        const TourSettings::FTourSettings& Settings,
        const TourUltra::FVehicleState& VehicleState);

    UNREALTOUR_API bool StepRow(FRuntimeState& State, int32 Delta);
    UNREALTOUR_API bool AdjustSelected(FRuntimeState& State, int32 Delta);
    UNREALTOUR_API void TickTimer(FRuntimeState& State, double Dt);

    // Frame-boundary synchronization (after ContactSim->Finish(), before ContactSim->Begin()).
    // Strictly 0-ULP no-op when unedited or on SU7 EV Brake Bias bypass.
    UNREALTOUR_API void ApplyToVehicleState(const FRuntimeState& State, TourUltra::FVehicleState& VehicleState);

    UNREALTOUR_API void BuildTelemetry(
        const FRuntimeState& State,
        const TourUltra::FVehicleState& VehicleState,
        FTourMfdTelemetry& Out);
}

UCLASS()
class ATourMode : public AGameModeBase
{
    GENERATED_BODY()
public:
    ATourMode();
    virtual void InitGame(const FString& Map, const FString& Options, FString& Error) override;
    virtual void RestartPlayer(AController* Player) override;
};

// Thin coordinator header for UnrealTour's primary vehicle pawn & session controller.
// Domain implementations live in focused translation units under Source/UnrealTour/Mode/:
//   - TourMode.cpp              : ATourMode, lifecycle (BeginPlay/InitDrive/EndPlay/Tick/ReturnToGrid)
//   - Mode/TourModeSettings.cpp : F1 Settings menu, INI/CLI load, physics/display/upscaling sync
//   - Mode/TourModeMenu.cpp     : Main menu state transitions, showroom & track showcase flow
//   - Mode/TourModeRace.cpp     : Multi-car grid spawn, participant tick, standings & spectator focus
//   - Mode/TourModeDrive.cpp    : Input routing, steering/assist/FFB, contact step, telemetry & gates
//   - Mode/TourModeCamera.cpp   : Chase/orbit/hood/menu/inspect camera rigs & fence avoidance
//   - Mode/TourModeAudio.cpp    : UTourAudioComponent lifecycle, 3D rival mixer, impact & focused audio
//   - Mode/TourModeCapture.cpp  : LookDev/track photo sweeps & screenshot automation hooks
//   - TourPowerLog.cpp / TourRecording.cpp : CSV power/telemetry loggers & collision recording
UCLASS()
class ATourDriver : public APawn
{
    GENERATED_BODY()
public:
    // --- Lifecycle & Core Overrides (TourMode.cpp / TourRecording.cpp / Mode/TourModeCamera.cpp) ---
    ATourDriver();
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    virtual void PossessedBy(AController* NewController) override;
    virtual void Tick(float Dt) override;
    virtual void CalcCamera(float DeltaTime, FMinimalViewInfo& OutResult) override;
    virtual void NotifyHit(UPrimitiveComponent* MyComp, AActor* Other, UPrimitiveComponent* OtherComp,
        bool bSelfMoved, FVector Location, FVector Normal, FVector Impulse, const FHitResult& Hit) override;
    void ReturnToGrid();
    bool BuildTrackRecoveryInput(TourTrackRecovery::FEligibilityInput& OutInput) const;
    TourTrackRecovery::FEligibilityResult EvaluateTrackRecoveryEligibility() const;
    bool IsTrackRecoveryEligible() const { return bTrackRecoveryEligible; }
    bool IsTrackRecoveryPromptVisible() const { return bTrackRecoveryEligible; }
    void ResetTrackRecoveryPrompt();
    bool RecoverPlayerToTrack();
    bool RecoverAiCarToTrack();
    TourAI::FAIRecoveryOutput StepAiTrackRecovery(float Dt, const FVector& Position,
        const FVector& Forward, const FVector& Velocity, const TourDrive::FProjection& Road,
        double GravelFrac);
    void ExitAutoDrive(const TCHAR* Source);

    // --- Settings & Physics Sync (Mode/TourModeSettings.cpp) ---
    void LoadResolvedSettings();
    void OpenSettings();
    void CloseSettings();
    void SaveAndApplySettings();
    void StageResetSettingsDefaults();
    void HandleSettingsInput(APlayerController* PC, float Dt = 0.f);
    static void SanitizePlayerDebugBindings(APlayerController* PC);
    void ApplyPhysicsSettings(bool bLog = false);
    void ApplyRuntimeSettings(bool bStartup, const TourSettings::FTourSettings* Previous);
    // Integration hook for a main/pause menu: call OpenSettings()/CloseSettings()
    // or set bEnableSettingsKey=false if the menu owns F1/Start while closed.
    bool bEnableSettingsKey = true;
    bool IsSettingsOpen() const { return SettingsMenu.bOpen; }
    TourSettings::FSettingsContext GetSettingsContext() const;
    FTourHudRuntimeState& GetHudRuntimeState() { return HudRuntimeState; }
    const FTourHudRuntimeState& GetHudRuntimeState() const { return HudRuntimeState; }
    bool IsHardwareWheelConnected() const { return WheelDevice && WheelDevice->IsConnected(); }
    bool IsManualDrive() const { return !bParticipantCar && !(bStraightTest || bProbe || bTest || bPhoto || bLapTest || bAutoDrive); }
    bool IsInteractiveAutoDrive() const { return bAutoDrive && AutoLapGoal == 0; }

    // --- In-Game ESC Pause Menu (HUD/TourSlatePauseMenu.cpp) ---
    bool IsPauseMenuOpen() const { return PauseMenu.bOpen; }
    bool IsPauseWorldActive() const { return bPauseWorldActive; }
    const TourPauseMenu::FState& GetPauseMenuState() const { return PauseMenu; }
    void OpenPauseMenu();
    void ClosePauseMenu();
    void PauseMenuRestartRace();
    void PauseMenuOpenSettings();
    void PauseMenuReturnToMenu();
    void PauseMenuExitGame();
    void ActivatePauseMenuOption(TourPauseMenu::EOption Option);
    bool HandlePauseMenuOptionClick(TourPauseMenu::EOption Option);
    void UpdatePauseMenuPointerHover(float SlateX, float SlateY);
    void HandlePauseMenuInput(APlayerController* PC);

    // --- Multi-Car Race Session & Spectator Contract (Mode/TourModeRace.cpp & Mode/TourModeMenu.cpp) ---
    void MenuSetRaceMode(TourMenu::ERaceMode Mode);
    void MenuMoveRaceMode(int32 Delta);
    void MenuStepLapCount(int32 Delta);
    void MenuSetLapCount(int32 Laps);
    void CycleMenuDifficulty(int32 Delta = 1);
    TourSettings::EAIDifficulty DifficultyBeforeEdit = TourSettings::EAIDifficulty::Medium;
    TStaticArray<TourSettings::FAiSlotPersonalityOverride, TourSettings::FTourSettings::AiPersonalitySlotCount> AiPersonalitiesBeforeEdit;
    void MenuSetAICount(int32 Count);
    void MenuMoveAICount(int32 Delta);
    TourMenu::ERaceMode GetActiveRaceMode() const { return ActiveRaceMode; }
    bool IsRaceCountingMode() const { return ActiveRaceMode != TourMenu::ERaceMode::Qualifying; }
    bool IsSpectatorSession() const { return ActiveRaceMode == TourMenu::ERaceMode::Spectate && !bParticipantCar; }
    bool IsMultiCarSession() const
    {
        return SessionOwner ? (SessionOwner->RaceCars.Num() > 1) : (RaceCars.Num() > 1);
    }
    const TourRace::FGridSlotSpec& GetActiveGridSlot() const { return ActiveGridSlot; }
    int32 GetRaceCarCount() const { return RaceCars.Num(); }
    int32 GetFocusCarIndex() const { return FocusCarIndex; }
    const ATourDriver* GetFocusedCar() const;
    ATourDriver* GetFocusedCarMutable();
    ATourDriver* GetRaceCar(int32 Index) const;
    void CycleFocusCar(int32 Delta);
    void SetFocusCar(int32 Index, bool bManualOverride = true);
    const TArray<TourRace::FCarStanding>& GetStandings() const { return Standings; }
    const TArray<TourRace::FCarTrackState>& GetCarTrackStates() const { return CarTrackStates; }
    const TourRace::FDriverIdentity& GetDriverIdentity() const { return DriverIdentity; }
    int32 GetCarRank(int32 CarIndex) const;
    // --- Spectate Broadcast TV Director Camera (Item 365 Wave 1 + Item 366 Wave 2) ---
    bool IsTvBroadcastCameraActive() const
    {
        return bTvBroadcastCamera && IsSpectatorSession() && !bMenu && !bInspect && !bPhoto && TvDirector.IsConfigured();
    }
    bool IsTvAutoBattleEnabled() const { return TvDirector.IsAutoBattleEnabled(); }
    bool IsTvManualOverrideHoldActive() const { return TvDirector.IsManualOverrideHoldActive(); }
    FString GetTvCameraHudLabel() const;
    const FTourTvDirector& GetTvDirector() const { return TvDirector; }
    FTourTvDirectorSnapshot GetTvDirectorSnapshot() const { return TvDirector.GetTvDirectorSnapshot(); }
    uint32 GetTvCameraCutId() const { return TvCameraCutId; }
    void SetTvBroadcastCameraActive(bool bActive);
    void SetTvAutoBattleEnabled(bool bEnabled);
    void ToggleTvAutoBattle();
    void CycleSpectateCameraView();
    FTourChaseCamera::EView GetChaseCameraView() const { return Chase.View; }
    void ForceNextTvCameraRig();
    void RegisterReplayTvDirectorHook(TourReplay::ITourReplayTvDirectorHook* Hook) { ReplayTvDirectorHook = Hook; }
    int32 GetLastAudioFocusCarIndex() const { return LastAudioFocusCarIndex; }
    double GetLastAudioRpm() const { return LastAudioRpm; }
    int32 GetCarContactCount() const { return CarContacts; }
    int32 GetWallCollisionCount() const { return Collisions; }
    int32 GetLostContactFrames() const { return LostContactFrames; }
    const TourRace::FCarTelemetryStats& GetTelemetryStats() const { return RaceStats; }
    TourRace::ERacecraftState GetRacecraftState() const { return CurrentRacecraftState; }
    bool IsParticipantCar() const { return bParticipantCar; }

    // --- Track-Limits Steward & End-of-Race Classification Contract (Item 227/230) ---
    const TourRaceRules::FCarPenaltyLedger& GetPenaltyLedger() const { return TrackLimitSteward.GetLedger(); }
    const TourRaceRules::FStewardEvent& GetActiveStewardEvent() const { return TrackLimitSteward.GetActiveBanner(); }
    double GetTotalPenaltySeconds() const { return TrackLimitSteward.GetLedger().TotalPenaltyS; }
    int32 GetActiveLapGoal() const { return SessionOwner ? SessionOwner->ActiveLapGoal : ActiveLapGoal; }
    bool IsFinalLapActive() const { return SessionOwner ? SessionOwner->bFinalLapTriggered : bFinalLapTriggered; }
    double GetFinalLapBannerRemainingS() const { return SessionOwner ? SessionOwner->FinalLapBannerRemainingS : FinalLapBannerRemainingS; }
    TourRace::ERaceFinishPhase GetRaceFinishPhase() const { return SessionOwner ? SessionOwner->RaceFinishPhase : RaceFinishPhase; }
    const TourRace::FFinishPresentationState& GetFinishPresentation() const { return SessionOwner ? SessionOwner->FinishPresentation : FinishPresentation; }
    const TourRace::FQualifyingPbBannerState& GetQualifyingPbBanner() const { return SessionOwner ? SessionOwner->QualifyingPbBanner : QualifyingPbBanner; }
    bool IsFinishSequenceActive() const { return GetFinishPresentation().IsActive(); }
    bool IsManualCooldownActive() const { return GetFinishPresentation().IsManualCooldown(); }
    bool IsCheckeredBannerActive() const { return GetFinishPresentation().IsCheckeredBannerActive(); }
    bool IsRaceResultsOpen() const { return GetFinishPresentation().IsResultsOpen(); }
    bool IsRaceResultsInteractive() const { return GetFinishPresentation().IsResultsInteractive(); }
    bool ShouldRunInteractiveFinishSequence() const;
    double GetCheckeredBannerElapsedS() const { return SessionOwner ? SessionOwner->CheckeredBannerElapsedS : CheckeredBannerElapsedS; }
    int32 GetCheckeredBannerRank() const { return SessionOwner ? SessionOwner->CheckeredBannerRank : CheckeredBannerRank; }
    const TArray<TourRace::FCarRaceResult>& GetFinalResults() const { return SessionOwner ? SessionOwner->FinalResults : FinalResults; }
    int32 GetRaceResultsFocusIndex() const { return SessionOwner ? SessionOwner->RaceResultsFocusIndex : RaceResultsFocusIndex; }
    void SetRaceResultsFocusIndex(int32 Index);
    void TriggerRaceResultsAction(TourRace::ERaceResultsAction Action);
    void HandleRaceResultsInput(APlayerController* PC, float Dt);
    bool HasCarFinishedRace() const { return bCarFinishedRace; }
    double GetCarRawFinishTimeS() const { return CarRawFinishTimeS; }
    // Future Replay Recording Hook (Option C: read-only zero-allocation snapshot + optional observer).
    void RegisterReplayFinishHook(TourReplay::ITourReplayFinishHook* Hook) { ReplayFinishHook = Hook; }
    const TourReplay::FTourFinishReplaySnapshot& GetFinishReplaySnapshot() const
    {
        return SessionOwner ? SessionOwner->FinishReplaySnapshot : FinishReplaySnapshot;
    }

    // --- Standing Start 5-Red-Lights Sequence (RFC-StandingStart-FiveRedLights) ---
    const TourStart::FTourStartSequenceState& GetStartSequence() const
    {
        return SessionOwner ? SessionOwner->StartSequence : StartSequence;
    }
    bool IsStartHoldActive() const { return GetStartSequence().IsHoldActive(); }
    double GetRaceElapsedSeconds() const { return GetStartSequence().RaceElapsedS; }

    // --- Live Circuit Signals Single Source of Truth (Wave 0 -> Track 3D + HUD 2D, zero physics/AI feedback) ---
    const TourCircuitSignals::FLiveCircuitSignalSnapshot& GetLiveCircuitSignals() const
    {
        return SessionOwner ? SessionOwner->LiveCircuitSignals : LiveCircuitSignals;
    }

    // --- HUD 2.2 Wave 2.2A: Read-only live race awareness (Fastest Lap, session best sectors, gap trend) ---
    const TourHudLayout::FTourFastestLapToast& GetFastestLapToast() const
    {
        return SessionOwner ? SessionOwner->FastestLapToast : FastestLapToast;
    }
    const TourRace::FLiveRaceAwarenessTracker& GetRaceAwarenessTracker() const
    {
        return SessionOwner ? SessionOwner->RaceAwarenessTracker : RaceAwarenessTracker;
    }
    double GetSessionBestSectorSeconds(int32 SectorIdx) const
    {
        const TourRace::FLiveRaceAwarenessTracker& T = GetRaceAwarenessTracker();
        return (SectorIdx >= 0 && SectorIdx < TourCircuitSignals::SectorCount) ? T.SessionBestSectorS[SectorIdx] : 0.0;
    }

    // --- Main Menu State & Actions (Mode/TourModeMenu.cpp) ---
    bool EnsureActiveTrack(TourTrackRegistry::ETourCircuitId TargetId);
    TourTrackRegistry::ETourCircuitId ActiveTrackId() const;
    const ATourTrack* GetActiveTrackActor() const { return Circuit.Get(); }
    int32 GetUpscalingCapsQueryCount() const { return UpscalingCapsQueryCount; }
    bool IsMenuHeavySwitchCoolingDown() const;
    bool IsInMenu() const { return bMenu; }
    bool IsMenuStartTransitionPending() const { return bMenuStartTransitionPending; }
    bool IsMenuPrewarmReady() const;
    void EnterMenu();
    void StartDriveFromMenu();
    void OpenMenuPage(TourMenu::EPage Page);
    void FinishMenuPage(bool bConfirm);
    int32 GetMenuHeaderTabIndex() const;
    void SwitchMenuHeaderTab(int32 TabIndex);
    void CycleMenuHeaderTab(int32 Delta);
    TourMenu::FGamepadNavEdge SampleMenuGamepadNav(APlayerController* PC);
    void OpenMenuQuitConfirm(bool bDefaultSelectQuit = false);
    void ResetMenuQuitConfirm();
    void HandleQuitConfirmChoice(bool bConfirmQuit);
    bool IsAILineupOpen() const { return AILineupOverlay.bOpen; }
    void OpenAILineupOverlay();
    void CloseAILineupOverlay();
    void NotifyAILineupChanged(bool bSettingsChanged = false);
    void HandleAILineupInput(APlayerController* PC, const TourMenu::FGamepadNavEdge& PadNav);
    void EnsureValidHomeFocus();
    void EnsureValidPageFocus();
    void SetMenuSlateNavigationSuppressed(bool bSuppress);
    void FocusGameViewportForMenu(APlayerController* PC, bool bApplyInputMode = false);
    TourMenu::EPage MenuPage = TourMenu::EPage::Home;
    TourMenu::FMenuState MenuBeforeEdit;
    TourAIGrid::FOverlayState AILineupOverlay;
    bool bMenuDetails = false;
    bool bMenuQuitConfirm = false;
    bool bMenuQuitConfirmSelectQuit = false;
    double MenuPreviewAt = 0., MenuRepeatAt = 0.;
    FKey MenuRepeatKey;
    TourMenu::FGamepadDiscreteNav MenuGamepadNav;
    uint64 SettingsOpenedFrame = 0;
    double SettingsInputClock = 0.;
    double SettingsVertRepeatAt = 0.;
    int32 SettingsVertRepeatDir = 0;
    double SettingsSliderRepeatAt = 0.;
    int32 SettingsSliderRepeatDir = 0;
    void MenuMoveFocus(int32 Delta);
    void MenuAdjust(int32 Delta);
    void MenuActivate();
    void MenuSelectPaint(int32 Index);
    void MenuSetMapView(TourMenu::EMapView View);
    void MenuMoveTimeOfDay(int32 Delta);
    void MenuSetTimeOfDay(TourAtmosphere::ETourTimeOfDaySetting Setting);
    void MenuMoveWeather(int32 Delta);
    void MenuSetWeather(TourAtmosphere::ETourWeather Weather);
    const TourAtmosphere::FTourResolvedAtmosphere& GetResolvedAtmosphere() const { return ActiveAtmosphere; }
    TourAtmosphere::ETourTireCompoundSetting GetSessionTireCompoundSetting() const { return SessionTireCompoundSetting; }
    TourAtmosphere::ETourTireCompound GetActiveTireCompound() const { return ActiveTireCompound; }
    TourAtmosphere::ETourWeatherRate GetSessionWeatherRate() const { return SessionWeatherRate; }
    uint32 GetSessionWeatherSeed() const { return SessionWeatherSeed; }
    const FTourWeatherRuntimeTelemetry& GetWeatherTelemetry() const { return Instruments.Weather; }
    void UpdateInstrumentsWeatherSnapshot();
    void ApplyActiveAtmosphere();
    void MenuSetFocus(TourMenu::EFocus Focus);
    void MenuQuit();
    void MenuOpenSettings();
    void MenuShowStatus(const FString& Text, double Seconds = 3.0);
    bool bMenu = false;
    // The active overlay owns all HUD drawing, input and hit targets.
    bool bMenuOverlay = false;
    TourMenu::FMenuState Menu;
    TourAtmosphere::FTourResolvedAtmosphere ActiveAtmosphere;
    TourAtmosphere::ETourTireCompoundSetting SessionTireCompoundSetting = TourAtmosphere::ETourTireCompoundSetting::Auto;
    TourAtmosphere::ETourTireCompound ActiveTireCompound = TourAtmosphere::ETourTireCompound::Slick;
    TourAtmosphere::ETourWeatherRate SessionWeatherRate = TourAtmosphere::ETourWeatherRate::Auto;
    uint32 SessionWeatherSeed = TourAtmosphere::DefaultWeatherSeed;
    FString MenuSettingsCommand;
    UPROPERTY(Transient) TObjectPtr<ATourMenuStage> MenuStage;

    // --- Public Vehicle, Telemetry & Settings State (read by HUD / Slate / Tests) ---
    const TourVehicleRegistry::FVehicleEntry& Vehicle() const { return *ActiveCar; }
    bool IsGT3() const { return bGT3; }
    TourDrive::FRoute Route;
    int32 LastRoadEdge = INDEX_NONE;
    TourDrive::FLap Lap;
    TourDrive::FTrackLimits TrackLimits;
    FTourTelemetry Instruments;
    float ThrottleInput = 0, BrakeInput = 0, SteeringInput = 0;
    TourDrive::FBrakeCue Cue;
    bool bShowCue = true;
    bool bAutoDrive = false;
    bool bRecovering = false;
    bool bWrongWay = false;
    bool bTrackRecoveryEligible = false;
    TourTrackRecovery::FPromptState TrackRecoveryPrompt;
    // Persistent user settings and in-game Settings menu (F1 / gamepad Start).
    TourSettings::FTourSettings Settings;
    TourSettings::FTourSettingsMenu SettingsMenu;
    TourSettings::FUpscalingCapabilities CachedUpscalingCaps;
    TourSettings::FUpscalingApplyResult LastUpscalingApply;
    bool AdjustSettingsDraft(TourSettings::ESettingId Id, int32 Direction, bool bToggleOnly = false);
    bool ApplyUpscalingQuickControl(TourSettings::ESettingId Id, int32 Direction);
    const TourPerf::FTourPerfOverlayStats& GetPerfOverlayStats() const;
    const TourRadar::FRuntimeState& GetProximityRadar() const { return ProximityRadar; }
    void UpdateProximityRadar(float Dt);
    // Real-time Physics Debug Telemetry Window (F6 toggle, F7 Compact/Full; Bot Item 323).
    bool IsPhysicsDebugOpen() const { return PhysicsDebugState.bOpen; }
    bool IsPhysicsDebugCompact() const { return PhysicsDebugState.bCompact; }
    void TogglePhysicsDebug();
    void TogglePhysicsDebugCompact();
    const TourPhysicsDebug::FOverlayState& GetPhysicsDebugState() const { return PhysicsDebugState; }
    // Physics 1.7 Wave 1A: Session-scoped in-race MFD electronics adjustment (BB / TC / ABS).
    const TourMfd::FRuntimeState& GetMfdState() const { return MfdState; }
    bool AdjustMfdRow(int32 Delta);
    bool AdjustMfdValue(int32 Delta);
    void SyncMfdToPhysics();
    const struct FTourContactSim* GetContactSimReadOnly() const { return ContactSim.Get(); }
    const UBoxComponent* GetChassisComponent() const { return Chassis.Get(); }
    double GetSteeringWheelTorqueNm() const { return SteeringWheelTorqueNm; }
    double GetFfbNormalized() const { return FfbNormalized; }
    int32 GetSolverSubsteps() const { return SolverSubsteps; }
    FString SettingsPath;
    FString SettingsStatus;
    float SettingsStatusUntil = 0.f;
    double Speed = 0;
    bool bInspect = false;
    const TourVehicleRegistry::FVehicleEntry* ActiveCar = &TourVehicleRegistry::All()[0];
    bool bUltra = false, bStraight = false, bGT3 = false;
    bool bBrakeAssistAid = false;
    double AutoBrakeAidPedal = 0.;
    double GripScale = 1.;
    TourUltra::FBattery Battery;
    TourUltra::FOutput Powertrain;
    TourUltra::FVehicleState TireState;
    // Unified per-wheel slip/surface telemetry contract (FL=0, FR=1, RL=2, RR=3),
    // consumed by Audio, Haptics, and Visuals (RFC Item 198 Wave 0).
    TourSlip::FWheelSlipVfxAudioState WheelSlipState[4];
    const TourSlip::FWheelSlipVfxAudioState* GetWheelSlipStates() const { return WheelSlipState; }
    const TourSlip::FWheelSlipVfxAudioState& GetWheelSlipState(int32 Corner) const
    {
        return WheelSlipState[FMath::Clamp(Corner, 0, 3)];
    }
    // Lock-free PT->GT collision telemetry populated by FTourContactSim (Wave 1A -> Wave 1B/Wave 2 contract).
    FTourCollisionEvent LastCollisionEvent;
    const FTourCollisionEvent& GetLastCollisionEvent() const { return LastCollisionEvent; }
    UPhysicalMaterial* GetChassisPhysMat() const { return ChassisPhysMat; }
    UProceduralMeshComponent* GetChassisCollider() const { return ChassisCollider; }

private:
    friend struct FTourContactSim;
    TSharedPtr<struct FTourContactSim> ContactSim;
#if WITH_DEV_AUTOMATION_TESTS
    friend struct TourDrive::FManualReplay;
    TOptional<TourDrive::FManualReplay> ManualReplay;
    friend struct FTourGroundCheck;
    TSharedPtr<struct FTourGroundCheck> GroundCheck;
    TSharedPtr<struct FTourC4Replay> Replay;
#endif
    UPROPERTY() TObjectPtr<UBoxComponent> Chassis;
    // Wave 1B: Welded 16-vertex boat-tapered chamfered convex hull (all 3 vehicles).
    // Marked bContributeToMass=false so Chaos COM, mass & diagonal box inertia stay
    // 100% anchored on Chassis at (0,0,0) with zero non-collision physics change.
    UPROPERTY() TObjectPtr<UProceduralMeshComponent> ChassisCollider;
    UPROPERTY(Transient) TObjectPtr<UPhysicalMaterial> ChassisPhysMat;
    UPROPERTY() TObjectPtr<UCameraComponent> Camera;
    UPROPERTY(Transient) TObjectPtr<UTourAudioComponent> DriveSound;
    UPROPERTY(Transient) TObjectPtr<UTourMenuBgmComponent> MenuBgm;
    UPROPERTY() TObjectPtr<ATourCarBody> Body;
    UPROPERTY() TObjectPtr<ATourTrack> Circuit;

    // --- Domain Internal Entry Points ---
    void InitDrive();                                                        // TourMode.cpp
    void ConfigureChassisCollider(const TourVehicleRegistry::FVehicleEntry& CarSpec); // TourMode.cpp
    void UpdateLiveCircuitSignals(float Dt);                                 // TourMode.cpp
    void PoseWheels(UWorld* World, ELevelTick TickType, float Dt);           // Mode/TourModeDrive.cpp
    TourDrive::FTrackLimitsSample UpdateCarTrackLimitsDetailed(float Dt, const FVector& Position, const FVector& Forward, int32 NearEdge, bool bActive);
    bool UpdateCarTrackLimits(float Dt, const FVector& Position, const FVector& Forward, int32 NearEdge, bool bActive);
    void TickCarStewardAndLap(float Dt, const FVector& Position, const FVector& Velocity,
        const TourDrive::FProjection& Road, const TourDrive::FTrackLimitsSample& LimitsSample, bool bStewardActive);
    void UpdateCarInstruments(float Dt, const FVector& Forward, const FVector& Velocity, double BodyKg, float Pedal, bool bUseChaseG);
    bool HandleDriveSessionInput(APlayerController* PC, float Dt, bool Live, bool& bOutMenuBlocking);
    void HandleMfdDriveInput(APlayerController* PC, float Dt, bool Live, bool bMenuBlocking);
    void StepPrimaryVehicleDrive(APlayerController* PC, float Dt, bool Live, bool bMenuBlocking,
        bool bReference, bool bKerbGrassPhotos, bool bCircuitPhotos);
    void InitHardwareWheelDevice();
    void SyncWheelDeviceConfig();
    void StopGamepadHaptics();
    void UpdateGamepadHaptics(APlayerController* PC, float Dt, int32 Contacts,
        const TourUltra::FContact (&Patches)[4]);
    void InitParticipantCar(const TourRace::FGridSlotSpec& Slot,             // Mode/TourModeRace.cpp
        TSharedPtr<const struct FTourTiles> SharedTiles,
        const TourSettings::FTourSettings& SessionSettings,
        int32 SessionLapGoal, int32 SessionSpeedCap, bool bForceHighDiff,
        bool bDeferAiPlan = false);
    TourDrive::FVehicleEnvelope BuildCurrentVehicleEnvelope() const;
    TourAI::FPhysics16LiveContext BuildCurrentPhysics16Context() const;
    void FinalizeParticipantAiPlan();
    void SpawnGridParticipants(const TArray<TourRace::FGridSlotSpec>& Grid);
    void DestroyGridParticipants();
    void UpdateRaceSession(float Dt, bool bAllowParallelDrivePrecompute = false);
    void UpdateRaceFinishState(float Dt);
    void OpenRaceResultsOverlay();
    void ResetFinishPresentationState(bool bRestoreCameraView);
    void EmitFinishReplayEvent(TourReplay::EFinishReplayEventKind Kind, int32 CarIndex, int32 Rank, double RawFinishTimeS, double SpeedKph);
    void RecordFinishReplayPoseSample();
    void TickParticipantCar(float Dt);
    void CheckMultiCarCompletion();
    void InitDriveAudio();                                                   // Mode/TourModeAudio.cpp
    void StartMenuBgm();
    void FadeOutMenuBgm();
    void StopMenuBgmImmediate();
    void UpdateMenuBgm(float Dt);
    void BuildCarSoundFrame(TourSound::FFrame& Sound) const;
    void ComputeAudioListener(FVector& OutPos, FRotator& OutRot, FVector& OutVelMps) const;
    void TriggerImpactAudio(const FVector& WorldLocation, TourSound::EImpactMaterial Material, float Intensity, float Scrape);
    void PublishFocusedAudio();
    void OnStartSequenceEvent(const TourStart::FStartSequenceEvent& Event);
    void TickMenu(float Dt);                                                 // Mode/TourModeMenu.cpp
    void ExecuteStartDriveFromMenu();
    void HandleMenuCommand(TourMenu::EMenuCommand Command);
    void SyncMenuStage(bool bSave);
    void FlushPendingMenuSave();
    void TriggerMenuHeavySwitchCooldown();
    void RequestMenuShot(const FString& Name);
    void ApplyMenuCamera();                                                  // Mode/TourModeCamera.cpp
    void UpdateChaseCamera(APlayerController* PC, float Dt, bool Live, double Kerb, const TourDrive::FProjection& Road);
    bool CheckTvCameraLineOfSight(const FVector& CamPosCm, const FVector& TargetRoofCm) const;
    void UpdateInspectAndPhotoCamera(APlayerController* PC, float Dt, bool Live,
        bool bReference, bool bKerbGrassPhotos, bool bCircuitPhotos);
    bool TickCaptureAndPhotoHooks(APlayerController* PC, float Dt,           // Mode/TourModeCapture.cpp
        bool& bOutReference, bool& bOutKerbGrassPhotos, bool& bOutCircuitPhotos);
    void InitOfflineCapture();
    void StepOfflineMovieAndAudioCapture(float Dt);
    void FinalizeOfflineCapture();
    void RebuildSharedBrakePlan();                                           // Mode/TourModeSettings.cpp
    void ApplyWindowResCommand();
    void ExecuteSettingsCommands(const TArray<FString>& Commands);
    void SetDrivePauseWorldState(bool bPaused);                              // HUD/TourSlatePauseMenu.cpp
    void BeginPowerLog();                                                    // TourPowerLog.cpp
    void SamplePower(double Dt, const FVector& Position, const FVector& Velocity, int32 Contacts,
                     const TourUltra::FContact (&Patches)[4], double Station);
    void FinishStraight(double T, const FVector& Position, const FVector& Velocity, int32 Contacts);
    void RecordManual(const TCHAR* Event, float Dt = 0, int32 Contacts = -1, double Slip = 0.); // TourRecording.cpp
    void StartRecording();
    void RecordFrame(float Dt, const TourDrive::FProjection& Road, int32 Contacts, double MaxSlip, bool NeedsReset,
        const TourUltra::FContact (&Patches)[4]);

    // --- Camera & Vehicle Runtime State ---
    FTourChaseCamera Chase;
    FTourTvDirector TvDirector;
    mutable TourLookDev::FTourAtmosphereRecipeCache CameraAtmosphereRecipeCache;
    bool bTvBroadcastCamera = false;
    bool bPendingTvForceCutNextRig = false;
    double TvLosCheckAccumS = 0.0;
    bool bTvLastLosOccluded = false;
    double TvAudioCutEnvelopeTimerS = 0.0;
    uint32 TvCameraCutId = 0;
    float Steer = 0, ManualDriverSteerDeg = 0, Azimuth = 0, Elevation = 14, Distance = 660;
    TourSteering::FCountersteerAssistState CountersteerAssistState;
    TourBrakeModes::FAutoBrakeState AutoBrakeAssistState;
    TourBrakePlanner::FBrakeEnvelope LastCueBrakeEnv = TourBrakePlanner::FBrakeEnvelope::GT3Race();
    float Spin[4] = {};
    double Time = 0;
    bool bTest = false, bRunning = false, bLapTest = false, bPhoto = false;
    int32 PhotoStage = 0;
    double MaxDeviation = 0.;
    double MaxEdgeExcursionCm = 0.;
    double MaxAsphaltExcursionCm = 0.;
    bool bHasEdgeExcursionSample = false;
    int32 LostContactFrames = 0;
    bool bProbe = false;
    bool bStraightTest = false;
    double HoldStart = -1., HoldX = 0., HoldDuration = 0., HoldDistance = 0., MaxDrift = 0.;
    TUniquePtr<FArchive> PowerLog;
    double PeakSpeed = 0, PeakYaw = 0, BrakeStation = -1;
    double MinDt = 1, MaxDt = 0;
    int32 Ticks = 0;
    int32 SolverSubsteps = 1;
    bool bPhysicsCompat = false;
    double SteeringWheelTorqueNm = 0., FfbNormalized = 0.;
    // Step 11B: 4-channel gamepad haptics (persistent UE handles) & DirectInput8 wheel device.
    TourHaptics::FHapticsState HapticsState;
    uint64 HapticsHandles[4] = {0, 0, 0, 0};
    bool bHapticsActive = false;
    double PendingImpactDeltaVMps = 0.;
    TUniquePtr<FTourWheelDevice> WheelDevice;
    bool bPrevWheelShiftUp = false, bPrevWheelShiftDown = false;
    int32 AutoLapGoal = 0;
    int32 SpeedCap = 173, Collisions = 0;
    int32 CarContacts = 0, SevereCarCollisions = 0;
    double LastCarContactTime = -10.;

    // --- Multi-Car Session State (session manager on primary pawn; role/identity on every car) ---
    bool bParticipantCar = false;
    UPROPERTY(Transient) TObjectPtr<ATourDriver> SessionOwner;
    UPROPERTY(Transient) TArray<TObjectPtr<ATourDriver>> RaceCars;
    TourMenu::ERaceMode ActiveRaceMode = TourMenu::ERaceMode::Race;
    int32 ActiveLapGoal = 0;
    bool bFinalLapTriggered = false;
    double FinalLapBannerRemainingS = 0.0;
    TourRace::ERaceFinishPhase RaceFinishPhase = TourRace::ERaceFinishPhase::Racing;
    TourRace::FFinishPresentationState FinishPresentation;
    TourRace::FQualifyingPbBannerState QualifyingPbBanner;
    TourReplay::FTourFinishReplaySnapshot FinishReplaySnapshot;
    TourReplay::ITourReplayFinishHook* ReplayFinishHook = nullptr;
    TourReplay::ITourReplayTvDirectorHook* ReplayTvDirectorHook = nullptr;
    FTourChaseCamera::EView SavedPreFinishCameraView = FTourChaseCamera::EView::Close;
    bool bHasSavedPreFinishCameraView = false;
    bool bPendingFinishSkip = false;
    double CheckeredBannerElapsedS = 0.0;
    int32 CheckeredBannerRank = 1;
    TArray<TourRace::FCarRaceResult> FinalResults;
    int32 RaceResultsFocusIndex = 0;
    TourMenu::FGamepadDiscreteNav RaceResultsGamepadNav;
    TourRaceRules::FTrackLimitSteward TrackLimitSteward;
    FVector2D PrevStewardPos2D = FVector2D::ZeroVector;
    bool bHasPrevStewardPos2D = false;
    bool bCarFinishedRace = false;
    double CarRawFinishTimeS = 0.0;
    double PostFinishElapsedS = 0.0;
    int32 FocusCarIndex = 0;
    TourRace::FDriverIdentity DriverIdentity;
    TourRace::FGridSlotSpec ActiveGridSlot;
    TArray<TourRace::FCarTrackState> CarTrackStates;
    TArray<TourRace::FDriverIdentity> CarIdentities;
    TArray<TourRace::FCarStanding> Standings;
    TourRace::FLeaderTimingBuffer LeaderTimingHistory;
    TourRace::FLiveRaceAwarenessTracker RaceAwarenessTracker;
    TourHudLayout::FTourFastestLapToast FastestLapToast;
    TourRace::FRacecraftMemory RacecraftMemory;
    TourAI::FAIRecoveryState AiRecoveryState;
    TourRace::ERacecraftState CurrentRacecraftState = TourRace::ERacecraftState::FreeAir;
    TourRace::FCarTelemetryStats RaceStats;
    double SmoothedRaceAccelMps2 = 0.;
    bool bHasSmoothedRaceAccel = false;
    TourSound::FFrame LastSoundFrame;
    double LastKerb = 0.;
    int32 LastAudioFocusCarIndex = 0;
    double LastAudioRpm = 950.;
    TArray<int32> LastAudioRivalIndices;
    double LastImpactAudioTime = -10.;
    double LastGlobalImpactAudioTime = -10.;
    float LastGlobalImpactIntensity = 0.f;
    bool bMultiCarFinished = false;
    TourStart::FTourStartSequenceState StartSequence;
    bool bStartSequenceEnabled = false;
    TourCircuitSignals::FLiveCircuitSignalSnapshot LiveCircuitSignals;
    TourCircuitSignals::FEvaluatorState LiveCircuitSignalState;

    // --- AI, Recording & Settings Runtime State ---
    struct FPrecomputedAiDrive
    {
        bool bValid = false;
        uint64 FrameCounter = MAX_uint64;
        float Dt = 0.f;
        int32 RoadEdge = INDEX_NONE;
        float Limit = 0.f;
        bool bShiftActive = false;
        float Input = 0.f;
        float Pedal = 0.f;
        float Brake = 0.f;
        double TargetSpeed = 0.0;
    };
    FPrecomputedAiDrive PrecomputedAiDrive;
    TOptional<TourDrive::FRacingDriver> Racer;
    TourBrakePlanner::FRouteBrakePlan SharedHighBrakePlan;
    double PreviousSlip = 0.;
    double TargetSpeed = 0, PreviousWallTime = 0;
    FString AutoOutput;
    TArray<int32> CaptureStations;
    TUniquePtr<FArchive> Telemetry;
    TourDrive::FManualLog ManualLog;
    float ManualLimit = 0;
    bool bInputReady = false;
    TourSettings::FCliOverrides SettingsCli;
    bool bSettingsOwnCursor = false;
    bool bSettingsLoadedFile = false;
    bool bPendingWindowApply = false;
    int32 DefaultScalabilityLevel = 3;
    bool bSettingsRuntimeApplied = false;
    TourSettings::FTourSettings LastAppliedRuntimeSettings;
    bool bUpscalingCapsCached = false;
    int32 UpscalingCapsQueryCount = 0;
    double LastProgress = 0, StalledSeconds = 0;
    float PeakThrottle = 0, PeakBrake = 0, Leftmost = 0, Rightmost = 0;

    // --- Main-Menu & Telemetry Runtime State (kept out of the pure model) ---
    double MenuCaptureAt = 0.;
    int32 MenuCaptureStep = 0;
    double MenuBenchStart = 0., MenuBenchSeconds = 0., MenuBenchWarmup = 0., MenuBenchFirst = 0.;
    int32 MenuBenchFrames = 0;
    int32 MenuBenchWarmFrames = 0;
    TArray<double> MenuBenchTimes;
    FString MenuShotDir;
    bool bMenuCapture = false;
    bool bMenuBench = false;
    bool bMenuNoSave = false;
    bool bMenuSaveDirty = false;
    bool bMenuSettingsSaveDirty = false;
    double MenuSaveDueAt = 0.;
    double MenuHeavySwitchCooldownUntil = 0.;
    uint64 MenuHeavySwitchFrame = 0;
    bool bStartedFromMenu = false;
    bool bMenuBgmActive = false;
    double MenuBgmFadeOutElapsed = 0.;
    bool bMenuStartTransitionPending = false;
    uint64 MenuStartTransitionFrame = 0;
    TOptional<bool> MenuTrackShowcaseState;
    TOptional<bool> MenuTrackOverviewAtmosphereState;
    TUniquePtr<FTourMenuPrewarmer> MenuPrewarmer;
    TUniquePtr<TourPerf::FTourPerfOverlayCollector> PerfOverlay;
    TourRadar::FRuntimeState ProximityRadar;
    TourPhysicsDebug::FOverlayState PhysicsDebugState;
    TourMfd::FRuntimeState MfdState;
    FTourHudRuntimeState HudRuntimeState;

    // --- In-Game Pause Menu Runtime State ---
    TourPauseMenu::FState PauseMenu;
    TourMenu::FGamepadDiscreteNav PauseGamepadNav;
    bool bPauseWorldActive = false;
    bool bPauseSavedCursor = false;
    bool bPauseSavedClickEvents = false;
    bool bPauseTransitionFrame = false;
    bool bSlateNavSuppressed = false;

    // --- Opt-In Offline Showcase Movie (HUD-Composited) & Frame-Synced Audio WAV Capture ---
    TUniquePtr<TourSound::FOfflineWavCapturer> OfflineAudioCapturer;
    FString OfflineMovieFramesDir;
    int32 OfflineMovieWarmupTicks = 0;
    int32 OfflineMovieFrameIndex = 0;
    int32 OfflineCaptureLapGoal = 0;
    double OfflineCapturePostCrossingS = -1.0;
    bool bOfflineMovieCaptureEnabled = false;
    bool bOfflineCaptureFinished = false;
};
