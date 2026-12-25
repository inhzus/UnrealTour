#pragma once
#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/GameModeBase.h"
#include "Camera/TourChaseCamera.h"
#include "TourDisplay.h"
#include "TourDrive.h"
#include "TourRoute.h"
#include "Vehicle/Physics/UltraDrive.h"
#include "TourRacingDriver.h"
#include "TourRaceSession.h"
#include "TourManual.h"
#include "TourSettings.h"
#include "Rendering/TourPerfOverlay.h"
#include "Audio/TourSound.h"

#include "Menu/TourMenuModel.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "TourMode.generated.h"

class ATourCarBody;
class ATourMenuStage;
class UBoxComponent;
class UCameraComponent;
class UTourAudioComponent;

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
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    virtual void Tick(float Dt) override;
    virtual void CalcCamera(float DeltaTime, FMinimalViewInfo& OutResult) override;
    virtual void NotifyHit(UPrimitiveComponent* MyComp, AActor* Other, UPrimitiveComponent* OtherComp,
        bool bSelfMoved, FVector Location, FVector Normal, FVector Impulse, const FHitResult& Hit) override;
    void ReturnToGrid();
    void ExitAutoDrive(const TCHAR* Source);
    void LoadResolvedSettings();
    void OpenSettings();
    void CloseSettings();
    void SaveAndApplySettings();
    void HandleSettingsInput(APlayerController* PC);
    void ApplyPhysicsSettings(bool bLog=false);
    void ApplyRuntimeSettings(bool bStartup, const TourSettings::FTourSettings* Previous);
    // Integration hook for a main/pause menu: call OpenSettings()/CloseSettings()
    // or set bEnableSettingsKey=false if the menu owns F1/Start while closed.
    bool bEnableSettingsKey=true;
    bool IsSettingsOpen() const { return SettingsMenu.bOpen; }
    bool IsManualDrive() const { return !bParticipantCar && !(bStraightTest || bProbe || bTest || bPhoto || bLapTest || bAutoDrive); }
    bool IsInteractiveAutoDrive() const { return bAutoDrive && AutoLapGoal==0; }
    // Multi-car race session & spectator switching contract (consumed by HUD & UI Item 90).
    void MenuSetRaceMode(TourMenu::ERaceMode Mode);
    void MenuMoveRaceMode(int32 Delta);
    void CycleMenuDifficulty();
    TourSettings::EAIDifficulty DifficultyBeforeEdit=TourSettings::EAIDifficulty::Medium;
    void MenuSetAICount(int32 Count);
    void MenuMoveAICount(int32 Delta);
    TourMenu::ERaceMode GetActiveRaceMode() const { return ActiveRaceMode; }
    bool IsSpectatorSession() const { return ActiveRaceMode == TourMenu::ERaceMode::Spectate && !bParticipantCar; }
    bool IsMultiCarSession() const { return RaceCars.Num() > 1; }
    int32 GetRaceCarCount() const { return RaceCars.Num(); }
    int32 GetFocusCarIndex() const { return FocusCarIndex; }
    const ATourDriver* GetFocusedCar() const;
    ATourDriver* GetFocusedCarMutable();
    ATourDriver* GetRaceCar(int32 Index) const;
    void CycleFocusCar(int32 Delta);
    void SetFocusCar(int32 Index);
    const TArray<TourRace::FCarStanding>& GetStandings() const { return Standings; }
    const TourRace::FDriverIdentity& GetDriverIdentity() const { return DriverIdentity; }
    int32 GetCarRank(int32 CarIndex) const;
    int32 GetLastAudioFocusCarIndex() const { return LastAudioFocusCarIndex; }
    double GetLastAudioRpm() const { return LastAudioRpm; }
    int32 GetCarContactCount() const { return CarContacts; }
    int32 GetWallCollisionCount() const { return Collisions; }
    int32 GetLostContactFrames() const { return LostContactFrames; }
    const TourRace::FCarTelemetryStats& GetTelemetryStats() const { return RaceStats; }
    TourRace::ERacecraftState GetRacecraftState() const { return CurrentRacecraftState; }
    bool IsParticipantCar() const { return bParticipantCar; }
    // Main menu state and actions (implementation in TourMode.cpp / Menu).
    bool IsInMenu() const { return bMenu; }
    void EnterMenu();
    void StartDriveFromMenu();
    void OpenMenuPage(TourMenu::EPage Page);
    void FinishMenuPage(bool bConfirm);
    TourMenu::EPage MenuPage=TourMenu::EPage::Home;
    TourMenu::FMenuState MenuBeforeEdit;
    bool bMenuDetails=false;
    double MenuPreviewAt=0., MenuRepeatAt=0.;
    FKey MenuRepeatKey;
    uint64 SettingsOpenedFrame=0;
    void MenuMoveFocus(int32 Delta);
    void MenuAdjust(int32 Delta);
    void MenuActivate();
    void MenuSelectPaint(int32 Index);
    void MenuSetMapView(TourMenu::EMapView View);
    void MenuSetFocus(TourMenu::EFocus Focus);
    void MenuQuit();
    void MenuOpenSettings();
    void MenuShowStatus(const FString& Text, double Seconds = 3.0);
    bool bMenu=false;
    // The active overlay owns all HUD drawing, input and hit targets.
    bool bMenuOverlay=false;
    TourMenu::FMenuState Menu;
    FString MenuSettingsCommand;
    UPROPERTY(Transient) TObjectPtr<ATourMenuStage> MenuStage;
    const TourVehicleRegistry::FVehicleEntry& Vehicle() const { return *ActiveCar; }
    bool IsGT3() const { return bGT3; }
    TourDrive::FRoute Route;
    TourDrive::FLap Lap;
    TourDrive::FTrackLimits TrackLimits;
    FTourTelemetry Instruments;
    float ThrottleInput=0, BrakeInput=0, SteeringInput=0;
    TourDrive::FBrakeCue Cue;
    bool bShowCue=true;
    bool bAutoDrive=false;
    bool bRecovering=false;
    bool bWrongWay=false;
    // Persistent user settings and in-game Settings menu (F1 / gamepad Start).
    TourSettings::FTourSettings Settings;
    TourSettings::FTourSettingsMenu SettingsMenu;
    TourSettings::FUpscalingApplyResult LastUpscalingApply;
    const TourPerf::FTourPerfOverlayStats& GetPerfOverlayStats() const;
    FString SettingsPath;
    FString SettingsStatus;
    float SettingsStatusUntil=0.f;
    double Speed=0;
    bool bInspect=false;
    const TourVehicleRegistry::FVehicleEntry* ActiveCar = &TourVehicleRegistry::All()[0];
    bool bUltra=false, bStraight=false, bGT3=false;
    bool bBrakeAssistAid=false;
    double AutoBrakeAidPedal=0.;
    double GripScale=1.;
    TourUltra::FBattery Battery;
    TourUltra::FOutput Powertrain;
    TourUltra::FVehicleState TireState;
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
    UPROPERTY() TObjectPtr<UCameraComponent> Camera;
    UPROPERTY(Transient) TObjectPtr<UTourAudioComponent> DriveSound;
    UPROPERTY() TObjectPtr<ATourCarBody> Body;
    UPROPERTY() TObjectPtr<class ATourTrack> Circuit;
    void PoseWheels(UWorld* World,ELevelTick TickType,float Dt);
    void InitDrive();
    void InitParticipantCar(const TourRace::FGridSlotSpec& Slot,
        TSharedPtr<const struct FTourTiles> SharedTiles,
        const TourSettings::FTourSettings& SessionSettings,
        int32 SessionLapGoal, int32 SessionSpeedCap, bool bForceHighDiff);
    void SpawnGridParticipants(const TArray<TourRace::FGridSlotSpec>& Grid);
    void DestroyGridParticipants();
    void UpdateRaceSession(float Dt);
    void TickParticipantCar(float Dt);
    void ComputeAudioListener(FVector& OutPos, FRotator& OutRot, FVector& OutVelMps) const;
    void TriggerImpactAudio(const FVector& WorldLocation, TourSound::EImpactMaterial Material, float Intensity, float Scrape);
    void PublishFocusedAudio();
    void CheckMultiCarCompletion();
    void TickMenu(float Dt);
    void ApplyMenuCamera();
    void HandleMenuCommand(TourMenu::EMenuCommand Command);
    void SyncMenuStage(bool bSave);
    void RequestMenuShot(const FString& Name);
    FTourChaseCamera Chase;
    float Steer=0, Azimuth=0, Elevation=14, Distance=660;
    float Spin[4]={};
    double Time=0;
    bool bTest=false, bRunning=false, bLapTest=false, bPhoto=false;
    int32 PhotoStage=0;
    double MaxDeviation=0.;
    int32 LostContactFrames=0;
    bool bProbe=false;
    bool bStraightTest=false;
    double HoldStart=-1., HoldX=0., HoldDuration=0., HoldDistance=0., MaxDrift=0.;
    TUniquePtr<FArchive> PowerLog;
    void BeginPowerLog();
    void SamplePower(double Dt,const FVector& Position,const FVector& Velocity,int32 Contacts,
                     const TourUltra::FContact (&Patches)[4],double Station);
    void FinishStraight(double T,const FVector& Position,const FVector& Velocity,int32 Contacts);
    double PeakSpeed=0, PeakYaw=0, BrakeStation=-1;
    double MinDt=1, MaxDt=0;
    int32 Ticks=0;
    int32 SolverSubsteps=1;
    bool bPhysicsCompat=false;
    double SteeringWheelTorqueNm=0., FfbNormalized=0.;
    int32 AutoLapGoal=0;
    int32 SpeedCap=173, Collisions=0;
    int32 CarContacts=0, SevereCarCollisions=0;
    double LastCarContactTime=-10.;
    // Multi-car session state (session manager on primary pawn; role/identity on every car).
    bool bParticipantCar=false;
    UPROPERTY(Transient) TObjectPtr<ATourDriver> SessionOwner;
    UPROPERTY(Transient) TArray<TObjectPtr<ATourDriver>> RaceCars;
    TourMenu::ERaceMode ActiveRaceMode=TourMenu::ERaceMode::Solo;
    int32 FocusCarIndex=0;
    TourRace::FDriverIdentity DriverIdentity;
    TourRace::FGridSlotSpec ActiveGridSlot;
    TArray<TourRace::FCarTrackState> CarTrackStates;
    TArray<TourRace::FDriverIdentity> CarIdentities;
    TArray<TourRace::FCarStanding> Standings;
    TourRace::FRacecraftMemory RacecraftMemory;
    TourRace::ERacecraftState CurrentRacecraftState=TourRace::ERacecraftState::FreeAir;
    TourRace::FCarTelemetryStats RaceStats;
    TourSound::FFrame LastSoundFrame;
    double LastKerb=0.;
    int32 LastAudioFocusCarIndex=0;
    double LastAudioRpm=950.;
    TArray<int32> LastAudioRivalIndices;
    double LastImpactAudioTime=-10.;
    double LastGlobalImpactAudioTime=-10.;
    float LastGlobalImpactIntensity=0.f;
    bool bMultiCarFinished=false;
    TOptional<TourDrive::FRacingDriver> Racer;
    TourBrakePlanner::FRouteBrakePlan SharedHighBrakePlan;
    void RebuildSharedBrakePlan();
    double PreviousSlip=0.;
    double TargetSpeed=0, PreviousWallTime=0;
    FString AutoOutput;
    TArray<int32> CaptureStations;
    TUniquePtr<FArchive> Telemetry;
    TourDrive::FManualLog ManualLog;
    float ManualLimit=0;
    void RecordManual(const TCHAR* Event,float Dt=0,int32 Contacts=-1,double Slip=0.);
    void StartRecording();
    void RecordFrame(float Dt, const TourDrive::FProjection& Road, int32 Contacts, double MaxSlip, bool NeedsReset,
        const TourUltra::FContact (&Patches)[4]);
    bool bInputReady=false;
    TourSettings::FCliOverrides SettingsCli;
    bool bSettingsOwnCursor=false;
    bool bSettingsLoadedFile=false;
    bool bPendingWindowApply=false;
    int32 DefaultScalabilityLevel=3;
    bool bSettingsRuntimeApplied=false;
    void ApplyWindowResCommand();
    void ExecuteSettingsCommands(const TArray<FString>& Commands);
    double LastProgress=0, StalledSeconds=0;
    float PeakThrottle=0, PeakBrake=0, Leftmost=0, Rightmost=0;
    // Main-menu runtime state (kept out of the pure model).
    double MenuCaptureAt=0.;
    int32 MenuCaptureStep=0;
    double MenuBenchStart=0., MenuBenchSeconds=0., MenuBenchWarmup=0., MenuBenchFirst=0.;
    int32 MenuBenchFrames=0;
    int32 MenuBenchWarmFrames=0;
    TArray<double> MenuBenchTimes;
    FString MenuShotDir;
    bool bMenuCapture=false;
    bool bMenuBench=false;
    bool bMenuNoSave=false;
    TOptional<bool> MenuTrackShowcaseState;
    TUniquePtr<TourPerf::FTourPerfOverlayCollector> PerfOverlay;
};
