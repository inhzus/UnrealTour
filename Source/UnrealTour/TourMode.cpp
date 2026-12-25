#include "TourMode.h"
#include "Audio/TourAudioComponent.h"
#include "Menu/TourMenuStage.h"
#include "Menu/TourMenuUI.h"
#include "Rendering/TourLookDev.h"
#include "Track/TourTrack.h"
#include "Track/CircuitLayout.h"
#include "Track/CircuitScenery.h"
#include "Vehicle/TourCarBody.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "Vehicle/TourSuspension.h"
#include "Vehicle/Physics/TourContactSim.h"
#include "Vehicle/Physics/TourVehicle.h"
#include "Vehicle/Physics/TourSteering.h"
#include "Vehicle/Physics/TourBrakeHardware.h"
#include "Vehicle/Physics/TourBrakeModes.h"
#include "Vehicle/Physics/TourAssists.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/BoxComponent.h"
#include "Components/DecalComponent.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "HAL/IConsoleManager.h"
#include "HAL/FileManager.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/AutomationTest.h"

#include "HAL/FileManager.h"
#include "Slate/SceneViewport.h"
#include "UnrealClient.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "TourGroundCheck.h"
#include "TourC4Replay.h"
#endif

namespace
{
    TourDrive::EAIDifficulty ToDriverDifficulty(TourSettings::EAIDifficulty Difficulty)
    {
        switch (Difficulty)
        {
        case TourSettings::EAIDifficulty::Low: return TourDrive::EAIDifficulty::Low;
        case TourSettings::EAIDifficulty::High: return TourDrive::EAIDifficulty::High;
        case TourSettings::EAIDifficulty::Medium:
        default: return TourDrive::EAIDifficulty::Medium;
        }
    }

    const TourMenu::FVehicleEntry& FindMenuVehicleEntry(const FString& VehicleId, const TourMenu::FMenuState& FallbackMenu)
    {
        for (const auto& Entry : TourMenu::Vehicles())
            if (Entry.Id.Equals(VehicleId, ESearchCase::IgnoreCase) || Entry.RegistryId.Equals(VehicleId, ESearchCase::IgnoreCase))
                return Entry;
        return TourMenu::GetVehicle(FallbackMenu);
    }

    const TourMenu::FPaintVariant* FindMenuPaintVariant(const TourMenu::FVehicleEntry& Veh, const FString& PaintId)
    {
        for (const auto& Paint : Veh.Paints)
            if (Paint.Id.Equals(PaintId, ESearchCase::IgnoreCase))
                return &Paint;
        return Veh.Paints.IsEmpty() ? nullptr : &Veh.Paints[0];
    }

    const FVector Grid(0,-ATourTrack::Radius, 51.);
    constexpr double Mass = 1300.;

    // Catch fencing has no camera collision. Project the end of the boom
    // onto the same barrier profile used to build the circuit. Pull the lens
    // inward about the cabin and widen it to keep the car framed.
    void ClearFence(FTourChaseCamera& Rig,const TourDrive::FRoute& Route,int32 Near,
                    const FVector2D& Car,double Heading)
    {
        static const TourCircuit::FLayout Course;
        const FVector2D Boom=FVector2D(Rig.Offset).GetRotated(Heading);
        const auto End=Route.Project(Car+Boom,Near);
        const FVector2D Right(-End.Tangent.Y,End.Tangent.X);
        const double Across=Boom|Right;
        const int32 Side=Across>0 ? 1 : 0;
        const double Room=Course.Wall(End.Edge,Side)-90.
            -FMath::Sign(Across)*((Car-End.Point)|Right);
        if (FMath::Abs(Across)<=FMath::Max(1.,Room)) return;
        const double Scale=FMath::Clamp(Room/FMath::Abs(Across),.30,1.);
        Rig.Offset=FMath::Lerp(FVector(0,0,30),Rig.Offset,Scale);
        Rig.Fov=FMath::Min(104.,2.*FMath::RadiansToDegrees(FMath::Atan(FMath::Tan(
            FMath::DegreesToRadians(Rig.Fov*.5))/Scale)));
    }

    double TargetKph(double Station, double Length)
    {
        static const TourCircuit::FLayout Circuit;
        // Work in metres and seconds. Reserve grip for steering corrections
        // and allow a little extra braking distance for the pedal response.
        constexpr double LateralAccel=7.4, Deceleration=5.4, Margin=13.;
        double SpeedSquared=48.*48.;
        for (const auto& Bend : Circuit.Bends)
        {
            const double Radius=(Bend.Exit-Bend.Entry)*.01/FMath::Abs(Bend.SignedAngle);
            const double ToEntry=(Bend.Entry-Station+(Station>Bend.Exit ? Length : 0.))*.01;
            const double BrakingDistance=FMath::Max(0.,ToEntry-Margin);
            SpeedSquared=FMath::Min(SpeedSquared,LateralAccel*Radius+2.*Deceleration*BrakingDistance);
        }
        // Brake on the straight before Maggotts. Waiting until the second
        // apex would load the rear tires during the steering reversal.
        if (Station<353500.)
            SpeedSquared=FMath::Min(SpeedSquared,21.*21.+2.*Deceleration*FMath::Max(0.,3450.-Station*.01));
        // Leave steering reserve for the curving approach to Vale.
        if (Station>505000. && Station<535500.) SpeedSquared=FMath::Min(SpeedSquared,30.*30.);
        return FMath::Sqrt(SpeedSquared)*3.6;
    }
}

ATourMode::ATourMode()
{
    DefaultPawnClass=ATourDriver::StaticClass();
    HUDClass=ATourDisplay::StaticClass();
}

void ATourMode::InitGame(const FString& Map, const FString& Options, FString& Error)
{
    Super::InitGame(Map,Options,Error);
    GetWorld()->SpawnActor<ATourTrack>();
}

void ATourMode::RestartPlayer(AController* Player)
{
    // Optional bounded AI test. Change the initial grid slot only.
    double Offset=0.;
    int32 Laps=0;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(),TEXT("TourAILaps="),Laps) && Laps>0)
        FParse::Value(FCommandLine::Get(),TEXT("TourAIGridOffsetM="),Offset);
    RestartPlayerAtTransform(Player, FTransform(Grid+FVector(0.,100.*FMath::Clamp(Offset,-4.,4.),0.)));
}

ATourDriver::ATourDriver()
{
    PrimaryActorTick.bCanEverTick=true;
    PrimaryActorTick.TickGroup=TG_PrePhysics;
    Chassis=CreateDefaultSubobject<UBoxComponent>(TEXT("Chassis"));
    SetRootComponent(Chassis);
    Chassis->InitBoxExtent(FVector(244,98,33));
    Chassis->SetCollisionProfileName(TEXT("PhysicsActor"));
    Chassis->SetSimulatePhysics(true);
    // Disable Chaos auto-sleep: TourContactSim cancels gravity every substep,
    // so Chaos sleep/wake transitions at |v| < 1 cm/s otherwise skip gravity on
    // the wake tick and cause a continuous stationary vertical bounce loop.
    Chassis->BodyInstance.SleepFamily=ESleepFamily::Custom;
    Chassis->BodyInstance.CustomSleepThresholdMultiplier=0.f;
    Chassis->SetAngularDamping(.68f);
    Chassis->SetLinearDamping(.008f);
    Chassis->SetUseCCD(true);
    Camera=CreateDefaultSubobject<UCameraComponent>(TEXT("Follow"));
    Camera->SetupAttachment(Chassis);
    Camera->SetAbsolute(false,true,false);
    Camera->SetFieldOfView(80.f);
    Camera->SetRelativeLocation(FVector(-660,0,220));
    Camera->SetWorldRotation(FRotator(-12,0,0));
    FTourLookDev::ConfigureCameraPostProcess(Camera->PostProcessSettings);
}

void ATourDriver::ExecuteSettingsCommands(const TArray<FString>& Commands)
{
    if (!GEngine || !GetWorld()) return;
    for (const FString& Command : Commands)
    {
        GEngine->Exec(GetWorld(), *Command);
    }
}

void ATourDriver::LoadResolvedSettings()
{
    const TCHAR* Args = FCommandLine::Get();
    SettingsPath = TourSettings::ResolveConfigPath(Args);
    SettingsCli = TourSettings::ParseCommandLine(Args);
    TourSettings::FTourSettings Defaults;
    TourSettings::ResetToDefaults(Defaults);
    Defaults.SetUpscaling(TourSettings::ReadDefaultGameUpscaling());
    TourSettings::Validate(Defaults);
    if (SettingsCli.bResetSettings)
    {
        TourSettings::SaveToFile(Defaults, SettingsPath);
        UE_LOG(LogTemp, Display, TEXT("TOUR settings reset to defaults file=%s"),
            *TourSettings::FriendlyPath(SettingsPath));
    }
    TourSettings::FTourSettings Saved = Defaults;
    bSettingsLoadedFile = false;
    if (!SettingsCli.bIgnoreUserSettings)
        bSettingsLoadedFile = TourSettings::LoadFromFile(Saved, SettingsPath);
    Settings = TourSettings::Resolve(Defaults, Saved, SettingsCli);
    SettingsMenu.Close();
    if (const IConsoleVariable* Quality = IConsoleManager::Get().FindConsoleVariable(TEXT("sg.ViewDistanceQuality")))
        DefaultScalabilityLevel = FMath::Clamp(Quality->GetInt(), 0, 4);
    UE_LOG(LogTemp, Display, TEXT("TOUR settings %s"),
        *TourSettings::SettingsSummary(Settings, SettingsPath, bSettingsLoadedFile, SettingsCli.bIgnoreUserSettings, SettingsCli));
}

void ATourDriver::ApplyPhysicsSettings(bool bLog)
{
    bPhysicsCompat = (Settings.PhysicsMode == TourSettings::EPhysicsMode::Compat) && !bGT3;
    if (bGT3)
    {
        TireState.ApplyProfile(TourVehicleRegistry::MakeProfile(Vehicle()));
        TireState.BrakeControllerConfig.Abs.bEnabled = Settings.bAbs;
        if (!Settings.bAbs)
            TireState.BrakeControllerConfig.Abs.Mode = TourBrakeController::EAbsMode::Off;
        else if (TireState.BrakeControllerConfig.Abs.Mode == TourBrakeController::EAbsMode::Off)
            TireState.BrakeControllerConfig.Abs.Mode = TourBrakeController::EAbsMode::Default;
        TireState.BrakeControllerConfig.Ebd.bEnabled = Settings.bEbd;
        TireState.BrakeControllerConfig.bWetMode =
            Settings.BrakeMode.Equals(TEXT("wet"), ESearchCase::IgnoreCase);
        TireState.AssistConfig.TcLevel = Settings.TcLevel;
        TireState.AssistConfig.EscLevel = Settings.EscLevel;
        TireState.AssistConfig.VectorLevel = Settings.VectorLevel;
        TireState.AssistConfig.LaunchLevel = Settings.bLaunchControl ? 1.0 : 0.0;
    }
    else
    {
        TourSettings::ApplyPhysics(Settings, TireState);
    }
    if (FParse::Param(FCommandLine::Get(),TEXT("TourContactLegacy"))) TireState.bContactFootprint=false;
    TourSettings::ApplyCliAssistOverrides(SettingsCli, Settings, TireState);
    bBrakeAssistAid = Settings.bBrakeAssist;
    GripScale = Settings.GripScale;
    const bool bAbsEnabledInit = !bPhysicsCompat && TireState.BrakeControllerConfig.Abs.bEnabled &&
        TireState.BrakeControllerConfig.Abs.Mode != TourBrakeController::EAbsMode::Off;
    Powertrain.AbsMode = bAbsEnabledInit ? 1 : 0;
    Powertrain.AbsLevel = bAbsEnabledInit ? int32(TireState.BrakeControllerConfig.Abs.Mode) : 0;
    Powertrain.bEbdEnabled = !bPhysicsCompat && TireState.BrakeControllerConfig.Ebd.bEnabled;
    if (bLog)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR physics mode=%s"), bPhysicsCompat ? TEXT("compat") : TEXT("active"));
        if (bPhysicsCompat)
        {
            UE_LOG(LogTemp, Display, TEXT("TOUR assists compat rollback (CLI overrides ignored)"));
        }
        else
        {
            UE_LOG(LogTemp, Display, TEXT("TOUR brake mode=%s"), *Settings.BrakeMode);
            UE_LOG(LogTemp, Display,
                TEXT("TOUR assists preset=%s abs=%d abs_mode=%s ebd=%d tc=%.2f esc=%.2f vector=%.2f launch=%.2f launch_mode=%d wheel_dyn=%d wheel_sensor=%d wet=%d"),
                TourAssists::PresetName(TourAssists::EPreset(TireState.AssistConfig.Preset)),
                int32(TireState.BrakeControllerConfig.Abs.bEnabled),
                TourBrakeController::AbsModeName(TireState.BrakeControllerConfig.Abs.Mode),
                int32(TireState.BrakeControllerConfig.Ebd.bEnabled), TireState.AssistConfig.TcLevel,
                TireState.AssistConfig.EscLevel, TireState.AssistConfig.VectorLevel, TireState.AssistConfig.LaunchLevel,
                TireState.AssistConfig.LaunchMode, int32(TireState.bWheelDynamics),
                int32(TireState.AssistConfig.bUseWheelSlipSensor), int32(TireState.BrakeControllerConfig.bWetMode));
        }
    }
}

void ATourDriver::ApplyWindowResCommand()
{
    if (Settings.WindowMode == TourSettings::ETourWindowMode::Default && Settings.Resolution == TEXT("default")) return;
    int32 Width = 1920, Height = 1080;
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
        PC->GetViewportSize(Width, Height);
    const TArray<FString> Commands = TourSettings::BuildDisplayCommands(Settings, DefaultScalabilityLevel, Width, Height, true);
    for (const FString& Command : Commands)
    {
        if (!Command.StartsWith(TEXT("r.SetRes "))) continue;
        ExecuteSettingsCommands(TArray<FString>{Command});
        UE_LOG(LogTemp, Display, TEXT("TOUR settings window %s"), *Command);
    }
}

void ATourDriver::RebuildSharedBrakePlan()
{
    SharedHighBrakePlan = {};
    if (bStraight || Route.Points.Num() < 4) return;
    TourDrive::FVehicleEnvelope Env;
    if (bGT3) Env.UseGT3(GripScale, TireState);
    else if (bUltra) Env.UseUltra(GripScale, bPhysicsCompat, *Settings.BrakeMode);
    else Env.Mass = Mass;
    if (Chassis)
        Env.HalfWidth = FMath::Max(Env.HalfWidth, .01 * Chassis->GetScaledBoxExtent().Y);
    SharedHighBrakePlan = TourDrive::FRacingDriver::BuildSharedHighPlan(Route, Env, 0.);
}

void ATourDriver::ApplyRuntimeSettings(bool bStartup, const TourSettings::FTourSettings* Previous)
{
    using namespace TourSettings;
    const bool bPhysicsChanged = bStartup || !Previous || !Previous->PhysicsEquals(Settings);
    if (bPhysicsChanged)
    {
        ApplyPhysicsSettings(!bSettingsRuntimeApplied);
        if (!bStartup && !bMenu)
        {
            RebuildSharedBrakePlan();
            const TourDrive::EAIDifficulty Diff = ToDriverDifficulty(Settings.AiDifficulty);
            const int32 LiveCap = Settings.AiSpeedCapKph > 0 ? FMath::Clamp(Settings.AiSpeedCapKph, 100, 173) : 0;
            for (ATourDriver* Car : RaceCars)
            {
                if (!IsValid(Car) || Car == this) continue;
                Car->Settings = Settings;
                Car->ApplyPhysicsSettings(false);
                if (Car->Racer && AutoLapGoal == 0)
                {
                    TourDrive::FVehicleEnvelope Env;
                    if (Car->bGT3) Env.UseGT3(Car->GripScale, Car->TireState);
                    else if (Car->bUltra) Env.UseUltra(Car->GripScale, Car->bPhysicsCompat, *Car->Settings.BrakeMode);
                    else Env.Mass = Mass;
                    if (Car->Chassis)
                        Env.HalfWidth = FMath::Max(Env.HalfWidth, .01 * Car->Chassis->GetScaledBoxExtent().Y);
                    Car->SpeedCap = LiveCap;
                    Car->Racer->Plan(Route, Env, LiveCap, Diff, Car->DriverIdentity.Personality);
                }
            }
        }
    }

    if (bStartup || !Previous || Previous->CameraView != Settings.CameraView)
        Chase.View = static_cast<FTourChaseCamera::EView>(static_cast<uint8>(Settings.CameraView));
    if (bStartup || !Previous || Previous->bCornerAdvice != Settings.bCornerAdvice)
        bShowCue = Settings.bCornerAdvice;
    const bool bAiChanged = bStartup || !Previous ||
        Previous->AiSpeedCapKph != Settings.AiSpeedCapKph ||
        Previous->AiDifficulty != Settings.AiDifficulty;
    if (bAiChanged && AutoLapGoal == 0 && ((bAutoDrive && Racer) || RaceCars.Num() > 1))
    {
        SpeedCap = Settings.AiSpeedCapKph > 0 ? FMath::Clamp(Settings.AiSpeedCapKph, 100, 173) : 0;
        const TourDrive::EAIDifficulty Diff = ToDriverDifficulty(Settings.AiDifficulty);
        if (bAutoDrive && Racer)
            Racer->Plan(Route, Racer->Car, SpeedCap, Diff, DriverIdentity.Personality);
        for (ATourDriver* Car : RaceCars)
        {
            if (IsValid(Car) && Car != this && Car->Racer)
            {
                Car->Settings = Settings;
                Car->SpeedCap = SpeedCap;
                Car->Racer->Plan(Route, Car->Racer->Car, SpeedCap, Diff, Car->DriverIdentity.Personality);
            }
        }
        UE_LOG(LogTemp, Display, TEXT("TOUR settings AI difficulty=%s cap=%d"),
            TourDrive::DifficultyName(Diff), SpeedCap);
    }

    const bool bAudioChanged = bStartup || !Previous ||
        !FMath::IsNearlyEqual(Previous->MasterVolume, Settings.MasterVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(Previous->EngineVolume, Settings.EngineVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(Previous->TireVolume, Settings.TireVolume, 1.e-6) ||
        !FMath::IsNearlyEqual(Previous->WindVolume, Settings.WindVolume, 1.e-6);
    if (bAudioChanged && !(bStartup && SettingsCli.bAudioCliOverride))
        ExecuteSettingsCommands(BuildAudioCommands(Settings));

    const bool bDisplayChanged = bStartup || !Previous ||
        Previous->WindowMode != Settings.WindowMode || Previous->Resolution != Settings.Resolution ||
        Previous->bVSync != Settings.bVSync || Previous->FpsCap != Settings.FpsCap ||
        Previous->Quality != Settings.Quality || Previous->bReflections != Settings.bReflections ||
        Previous->bClouds != Settings.bClouds;
    if (bDisplayChanged)
    {
        if (!bStartup && Previous && Previous->Quality != Settings.Quality &&
            Settings.Quality == EQualityPreset::EngineDefault)
        {
            ExecuteSettingsCommands(TArray<FString>{FString::Printf(TEXT("Scalability %d"), DefaultScalabilityLevel)});
        }
        TArray<FString> Display = BuildDisplayCommands(Settings, DefaultScalabilityLevel, 0, 0, false);
        if (bStartup)
        {
            TArray<FString> Filtered;
            for (const FString& Command : Display)
            {
                if (SettingsCli.bQualityCliOverride &&
                    (Command.StartsWith(TEXT("Scalability ")) || Command.StartsWith(TEXT("r.Lumen.Reflections.Allow ")))) continue;
                if (SettingsCli.bFpsCliOverride && Command.StartsWith(TEXT("t.MaxFPS "))) continue;
                if (SettingsCli.bVsyncCliOverride && Command.StartsWith(TEXT("r.VSync "))) continue;
                Filtered.Add(Command);
            }
            ExecuteSettingsCommands(Filtered);
        }
        else
        {
            ExecuteSettingsCommands(Display);
            ApplyWindowResCommand();
        }
        if (!(bStartup && SettingsCli.bQualityCliOverride))
            FTourLookDev::SetCloudsVisible(GetWorld(), Settings.bClouds);
    }
    const bool bUpscalingChanged = bStartup || !Previous || !Previous->UpscalingEquals(Settings);
    if (bUpscalingChanged)
    {
        LastUpscalingApply = FTourLookDev::ApplyUpscaling(Settings.GetUpscaling(), !bStartup);
    }
    if (PerfOverlay)
    {
        PerfOverlay->SetEnabled(Settings.PerfOverlay != TourSettings::EPerfOverlayMode::Off && !bMenu);
    }
    if (bStartup)
    {
        bPendingWindowApply = !SettingsCli.bDisplayCliOverride &&
            (Settings.WindowMode != ETourWindowMode::Default || Settings.Resolution != TEXT("default"));
    }
    bSettingsRuntimeApplied = true;
}

void ATourDriver::OpenSettings()
{
    if (SettingsMenu.bOpen) return;
    SettingsMenu.Open(Settings);
    SettingsOpenedFrame=GFrameCounter;
    bMenuOverlay=bMenu;
    MenuRepeatKey=FKey();
    APlayerController* PC=Cast<APlayerController>(GetController());
    bSettingsOwnCursor=PC && !PC->bShowMouseCursor && !GIsAutomationTesting &&
        !FParse::Param(FCommandLine::Get(),TEXT("TourSettingsShot"));
    if (bSettingsOwnCursor)
    {
        PC->bShowMouseCursor=true;
        PC->SetInputMode(FInputModeGameAndUI().SetHideCursorDuringCapture(false));
    }
    SettingsStatus.Reset();
    SettingsStatusUntil = 0.f;
    UE_LOG(LogTemp, Display, TEXT("TOUR settings menu open"));
}

void ATourDriver::CloseSettings()
{
    if (!SettingsMenu.bOpen) return;
    if (bSettingsOwnCursor)
    {
        if (APlayerController* PC=Cast<APlayerController>(GetController()))
        {
            PC->bShowMouseCursor=false;
            PC->SetInputMode(FInputModeGameOnly().SetConsumeCaptureMouseDown(false));
        }
        bSettingsOwnCursor=false;
    }
    SettingsMenu.Close();
    bMenuOverlay=false;
    UE_LOG(LogTemp, Display, TEXT("TOUR settings menu close"));
}

void ATourDriver::SaveAndApplySettings()
{
    const TourSettings::FTourSettings Previous = Settings;
    Settings = SettingsMenu.Draft;
    DifficultyBeforeEdit = Settings.AiDifficulty;
    TourSettings::Validate(Settings);
    SettingsMenu.Draft = Settings;
    FString Error;
    const bool bSaved = TourSettings::SaveToFile(Settings, SettingsPath, &Error);
    const bool bUpscalingChanged = !Previous.UpscalingEquals(Settings);
    ApplyRuntimeSettings(false, &Previous);
    SettingsMenu.bDirty = !bSaved;
    if (!bSaved)
    {
        SettingsStatus = FString::Printf(TEXT("Save failed: %s"), *Error);
    }
    else if (bUpscalingChanged && !LastUpscalingApply.StatusMessage.IsEmpty())
    {
        SettingsStatus = FString::Printf(TEXT("Saved (%s)"), *LastUpscalingApply.StatusMessage);
    }
    else
    {
        SettingsStatus = FString::Printf(TEXT("Saved to %s"), *TourSettings::FriendlyPath(SettingsPath));
    }
    SettingsStatusUntil = float(Time) + 4.f;
    UE_LOG(LogTemp, Display, TEXT("TOUR settings apply saved=%d path=%s physics=%s brake_mode=%s"),
        bSaved ? 1 : 0, *TourSettings::FriendlyPath(SettingsPath),
        Settings.PhysicsMode == TourSettings::EPhysicsMode::Compat ? TEXT("compat") : TEXT("active"), *Settings.BrakeMode);
}

void ATourDriver::HandleSettingsInput(APlayerController* PC)
{
    if (!PC || !SettingsMenu.bOpen || SettingsOpenedFrame==GFrameCounter) return;
    auto Pressed = [PC](FKey Key) { return PC->WasInputKeyJustPressed(Key); };
    if (Pressed(EKeys::Escape) || Pressed(EKeys::Gamepad_FaceButton_Right))
    {
        CloseSettings();
        return;
    }
    if (Pressed(EKeys::Q) || Pressed(EKeys::PageUp) || Pressed(EKeys::Gamepad_LeftShoulder))
        SettingsMenu.MoveCategory(-1);
    if (Pressed(EKeys::E) || Pressed(EKeys::PageDown) || Pressed(EKeys::Gamepad_RightShoulder))
        SettingsMenu.MoveCategory(1);
    if (Pressed(EKeys::MouseScrollUp) || Pressed(EKeys::Up) || Pressed(EKeys::W) || Pressed(EKeys::Gamepad_DPad_Up))
        SettingsMenu.MoveSelection(-1);
    if (Pressed(EKeys::MouseScrollDown) || Pressed(EKeys::Down) || Pressed(EKeys::S) || Pressed(EKeys::Gamepad_DPad_Down))
        SettingsMenu.MoveSelection(1);
    if (Pressed(EKeys::Left) || Pressed(EKeys::A) || Pressed(EKeys::Gamepad_DPad_Left))
        SettingsMenu.AdjustSelected(-1);
    if (Pressed(EKeys::Right) || Pressed(EKeys::D) || Pressed(EKeys::Gamepad_DPad_Right))
        SettingsMenu.AdjustSelected(1);
    const bool ClickActivate=Pressed(EKeys::LeftMouseButton) && ATourDisplay::HandleSettingsClick(*this,PC);
    if (!SettingsMenu.bOpen) return;
    if (ClickActivate || Pressed(EKeys::Enter) || Pressed(EKeys::SpaceBar) || Pressed(EKeys::Gamepad_FaceButton_Bottom))
    {
        const TourSettings::EMenuAction Action = SettingsMenu.ActivateSelected();
        if (Action == TourSettings::EMenuAction::ApplyAndSave)
            SaveAndApplySettings();
        else if (Action == TourSettings::EMenuAction::ResetDefaults)
        {
            SettingsStatus = TEXT("Defaults staged - select Save & Apply to persist");
            SettingsStatusUntil = float(Time) + 4.f;
        }
        else if (Action == TourSettings::EMenuAction::Close)
            CloseSettings();
    }
}
const TourPerf::FTourPerfOverlayStats& ATourDriver::GetPerfOverlayStats() const
{
    static const TourPerf::FTourPerfOverlayStats EmptyStats;
    return PerfOverlay ? PerfOverlay->GetStats() : EmptyStats;
}

void ATourDriver::BeginPlay()
{
    Super::BeginPlay();
    if (bParticipantCar) return;
    SessionOwner=this;
    PerfOverlay=MakeUnique<TourPerf::FTourPerfOverlayCollector>(true);
#if WITH_DEV_AUTOMATION_TESTS
    extern void StartDisplayProbe(ATourDriver&);
    if (!GIsEditor) StartDisplayProbe(*this);
#endif
    for (TActorIterator<ATourTrack> It(GetWorld()); It; ++It) { Circuit=*It; break; }
    FWorldDelegates::OnWorldPostActorTick.AddUObject(this,&ATourDriver::PoseWheels);
    // Load persisted menu selections (default < user < CLI) for every standalone
    // session so the next drive honours the last menu choice.
    LoadResolvedSettings();
    TourMenu::SetSettingsHook([](ATourDriver& Driver)
    {
        Driver.OpenSettings();
        return Driver.IsSettingsOpen();
    });
    const TCHAR* CmdLine=FCommandLine::Get();
    bMenuNoSave=FParse::Param(CmdLine,TEXT("TourNoMenuSave"));
    // Main menu is opt-in with -TourMenu. Tests, photos and bounded AI runs
    // always bypass it so existing automation keeps its direct grid start.
    bool bWantMenu=false;
    if (!GIsEditor && GetWorld()->WorldType==EWorldType::Game &&
        FParse::Param(CmdLine,TEXT("TourMenu")) && !FParse::Param(CmdLine,TEXT("TourDirect")))
    {
        int32 Laps=0;
        const bool bAutomation=FParse::Param(CmdLine,TEXT("TourSmoke"))||FParse::Param(CmdLine,TEXT("TourProbe"))
            ||FParse::Param(CmdLine,TEXT("TourLapTest"))||FParse::Param(CmdLine,TEXT("TourPhoto"))
            ||FParse::Param(CmdLine,TEXT("TourStraightTest"))||FParse::Param(CmdLine,TEXT("TourSequence"))
            ||FParse::Param(CmdLine,TEXT("TourLookShots"))||FParse::Param(CmdLine,TEXT("TourMeasure"))
            ||FParse::Param(CmdLine,TEXT("TourGroundCheck"))||FParse::Param(CmdLine,TEXT("TourC4Replay"))
            ||FParse::Param(CmdLine,TEXT("TourKestrel"))||FParse::Param(CmdLine,TEXT("TourSettingsShot"))
            ||(FParse::Value(CmdLine,TEXT("TourAILaps="),Laps)&&Laps>0);
        bWantMenu=!bAutomation;
    }
    // Keep deterministic test/benchmark runs independent of saved MainMenu.ini
    // (defaults + explicit CLI overrides only), matching TourSettings behaviour.
    if (SettingsCli.bIgnoreUserSettings && !bWantMenu)
    {
        const TourMenu::FConfigValues Defaults=TourMenu::ReadConfigFile(TourMenu::DefaultMenuConfigPath());
        const TourMenu::FConfigValues EmptyUser;
        const TourMenu::FConfigValues Cli=TourMenu::CliConfig();
        TourMenu::ResolveConfig(Menu,Defaults,EmptyUser,Cli,&MenuSettingsCommand);
    }
    else
    {
        TourMenu::LoadMenuState(Menu,&MenuSettingsCommand);
    }
    if (bWantMenu)
    {
        ApplyRuntimeSettings(true,nullptr);
        EnterMenu();
        return;
    }
    InitDrive();
}

void ATourDriver::InitDrive()
{
    // Reset per-session state so a menu-driven start (including after returning
    // to the menu with M) is identical to the original BeginPlay path.
    DestroyGridParticipants();
    bMenu=false;
    if (PerfOverlay)
    {
        PerfOverlay->Reset();
        PerfOverlay->SetEnabled(Settings.PerfOverlay != TourSettings::EPerfOverlayMode::Off);
    }
    bInputReady=false;
    bUltra=bStraight=false;
    bBrakeAssistAid=false;
    GripScale=1.;
    ThrottleInput=BrakeInput=SteeringInput=0.f;
    AutoBrakeAidPedal=0.;
    Speed=0.;
    bAutoDrive=bRunning=false;
    bRecovering=bWrongWay=bInspect=false;
    bTest=bLapTest=bPhoto=bProbe=bStraightTest=false;
    Time=0.;
    AutoLapGoal=0; SpeedCap=173; Collisions=0;
    CarContacts=0; SevereCarCollisions=0; LastCarContactTime=-10.;
    LostContactFrames=0; MaxDeviation=0.; MaxDrift=0.;
    PeakSpeed=PeakYaw=0.; BrakeStation=-1.;
    MinDt=1.; MaxDt=0.; Ticks=0;
    PeakThrottle=PeakBrake=Leftmost=Rightmost=0.f;
    LastProgress=StalledSeconds=0.;
    FocusCarIndex=0;
    LastKerb=0.;
    LastSoundFrame={};
    LastAudioFocusCarIndex=0;
    LastAudioRpm=950.;
    LastAudioRivalIndices.Reset();
    LastImpactAudioTime=-10.;
    LastGlobalImpactAudioTime=-10.;
    LastGlobalImpactIntensity=0.f;
    bMultiCarFinished=false;
    RacecraftMemory={};
    CurrentRacecraftState=TourRace::ERacecraftState::FreeAir;
    RaceStats.Reset();
    Standings.Reset();
    CarTrackStates.Reset();
    CarIdentities.Reset();
    RaceCars.Reset();
    Racer.Reset();
    ContactSim.Reset();
#if WITH_DEV_AUTOMATION_TESTS
    ManualReplay.Reset();
    GroundCheck.Reset();
    Replay.Reset();
#endif
    PowerLog.Reset();
    Telemetry.Reset();
    ManualLog.File.Reset();

    const TCHAR* CmdLine=FCommandLine::Get();
    bStraight=FParse::Param(CmdLine,TEXT("TourStraight"));
    bStraightTest=FParse::Param(CmdLine,TEXT("TourStraightTest"));
    bLapTest=FParse::Param(CmdLine,TEXT("TourLapTest"));
    bProbe=FParse::Param(CmdLine,TEXT("TourProbe"));
    bPhoto=FParse::Param(CmdLine,TEXT("TourPhoto"));
    bTest=FParse::Param(CmdLine,TEXT("TourSmoke"));

    // Build circuit route before grid placement so staggered slots project cleanly.
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    Route.Init(Samples,ATourTrack::HalfWidth);

    // Single-car automation/smoke/straight modes always stay Solo to preserve all existing gates.
    const bool bSingleCarAutomation=bTest||bProbe||bLapTest||bPhoto||bStraight||bStraightTest
        ||FParse::Param(CmdLine,TEXT("TourManualReplay"))||FParse::Param(CmdLine,TEXT("TourGroundCheck"))
        ||FParse::Param(CmdLine,TEXT("TourC4Replay"));
    TourMenu::FMenuState SessionMenu=Menu;
    if (bSingleCarAutomation)
        TourMenu::SetRaceMode(SessionMenu,TourMenu::ERaceMode::Solo);
    ActiveRaceMode=SessionMenu.RaceMode;

    FString CliGridSpec;
    FParse::Value(CmdLine,TEXT("TourGridCars="),CliGridSpec,false);
    const TArray<TourRace::FGridSlotSpec> GridSpec=TourRace::BuildGrid(SessionMenu,CliGridSpec);
    ActiveGridSlot=GridSpec[0];
    DriverIdentity=ActiveGridSlot.Identity;

    // Position Car 0 on its staggered grid slot in multi-car sessions (Solo keeps exact Grid).
    if (GridSpec.Num()>1 && !bStraight)
    {
        const FTransform SlotTx=TourRace::ComputeGridTransform(Route,ActiveGridSlot,Grid.Z);
        SetActorLocationAndRotation(SlotTx.GetLocation(),SlotTx.GetRotation().Rotator(),
            false,nullptr,ETeleportType::TeleportPhysics);
        Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
        Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
        Lap.ResetGridSlot(ActiveGridSlot.StationOffsetM*100.,Route.Length);
    }

    const TourMenu::FVehicleEntry& CarMenuEntry=FindMenuVehicleEntry(DriverIdentity.VehicleId,SessionMenu);
    const TourVehicleRegistry::FVehicleEntry* RequestedCar=TourVehicleRegistry::Find(CarMenuEntry.RegistryId);
    const FTransform BodyTx(GetActorRotation(), GetActorLocation());
    Body=GetWorld()->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), BodyTx, this);
    if (Body)
    {
        Body->SetRequestedVehicle(RequestedCar);
        Body->FinishSpawning(BodyTx);
        Body->AttachToActor(this, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
    }
    // Use the loaded vehicle even when an unavailable mesh triggered a fallback.
    if (Body) ActiveCar = &Body->Vehicle();
    const auto& CarSpec = Vehicle();
    bGT3 = CarSpec.bGT3();
    if (Body)
    {
        if (const TourMenu::FPaintVariant* Paint=FindMenuPaintVariant(CarMenuEntry,DriverIdentity.PaintId))
        {
            Body->SetPaintVariant(Paint->Color,Paint->Metallic,Paint->Roughness,Paint->Coat,Paint->CoatRoughness);
            DriverIdentity.AccentColor=Paint->Color;
        }
    }
    const bool bLegacy=FParse::Param(CmdLine,TEXT("TourLegacy"));
    bUltra=Body && (bGT3 || ((&Body->Layout()==&SU7Layout) && !bLegacy));
    Instruments.DisplayRedline=CarSpec.RedlineRpm;
    if (!CarSpec.CollisionExtentCm.IsZero()) Chassis->SetBoxExtent(CarSpec.CollisionExtentCm, false);
    else Chassis->SetBoxExtent(FVector(244,98,33), false);
    Powertrain={};
    ApplyRuntimeSettings(true,nullptr);
    Chassis->SetMassOverrideInKg(NAME_None,bUltra ? TireState.Profile.MassKg : Mass);
    if (bUltra)
    {
        Chassis->SetLinearDamping(0.f);
        UE_LOG(LogTemp,Display,TEXT("TOUR grip scale %.3f"),GripScale);
    }
    // Follow the visual shell's heave and roll, including the static mesh path.
    if (auto* Shadow=FTourLookDev::AttachCarGroundingShadow(Body.Get()))
    {
        // M_ContactAO was authored for a 270 x 164 cm footprint centered at +5 cm.
        const auto& Layout=Body->Layout();
        const double Stretch=Layout.Base()/KestrelLayout.Base();
        Shadow->SetRelativeScale3D(FVector(1.,Layout.HalfTrack/KestrelLayout.HalfTrack,Stretch));
        Shadow->SetRelativeLocation(FVector((Layout.Front-Layout.Rear)*.5-3.*Stretch,0.,-50.));
    }
    RebuildSharedBrakePlan();
    if (bUltra && !bStraight && Circuit) ContactSim=MakeShared<FTourContactSim>(*this);
    UE_LOG(LogTemp,Display,TEXT("TOUR circuit %.2f m, %d stations"),Route.Length/100.,Samples.Num());
    if (!bPhoto && GetWorld()->GetAudioDeviceRaw() && !FParse::Param(CmdLine,TEXT("NoTourAudio")))
    {
        DriveSound=NewObject<UTourAudioComponent>(this);
        DriveSound->SetupAttachment(Chassis);
        DriveSound->RegisterComponent();
        DriveSound->Start();
    }
#if WITH_DEV_AUTOMATION_TESTS
    FString Capture;
    if (bStraight && !GIsEditor && FParse::Value(CmdLine,TEXT("TourC4Replay="),Capture,false))
        Replay=FTourC4Replay::Create(*this,Capture);
    if (FParse::Param(CmdLine,TEXT("TourGroundCheck")) && Body)
    {
        GroundCheck=MakeShared<FTourGroundCheck>(*this);
    }
#endif
    if (!GIsEditor && GetWorld()->WorldType==EWorldType::Game && !(bTest || bProbe || bLapTest || bPhoto))
    {
        FParse::Value(CmdLine,TEXT("TourAILaps="),AutoLapGoal);
        const bool bSpectateMode=(ActiveRaceMode==TourMenu::ERaceMode::Spectate);
        bAutoDrive=bSpectateMode || (ActiveRaceMode==TourMenu::ERaceMode::Solo && (FParse::Param(CmdLine,TEXT("TourAI")) || AutoLapGoal>0));
        if (bAutoDrive)
        {
            const bool Capped=FParse::Value(CmdLine,TEXT("TourCap="),SpeedCap);
            const bool bTourAI=bSpectateMode || FParse::Param(CmdLine,TEXT("TourAI"));
            // Preserve the bounded AutoDrive benchmark. -TourAI and Spectate select
            // the interactive racing driver, optionally recording for N laps.
            if (bTourAI)
            {
                SpeedCap=Capped ? FMath::Max(100,SpeedCap) :
                    (Settings.AiSpeedCapKph>0 ? FMath::Clamp(Settings.AiSpeedCapKph,100,173) : 0);
                TourDrive::FVehicleEnvelope Car;
                if (bGT3) Car.UseGT3(GripScale,TireState);
                else if (bUltra) Car.UseUltra(GripScale,bPhysicsCompat,*Settings.BrakeMode);
                else Car.Mass=Mass;
                Car.HalfWidth=FMath::Max(Car.HalfWidth,.01*Chassis->GetScaledBoxExtent().Y);
                const TourDrive::EAIDifficulty Diff=ToDriverDifficulty(Settings.AiDifficulty);
                Racer.Emplace().Plan(Route,Car,SpeedCap,Diff,DriverIdentity.Personality);
            }
            else
            {
                if (!Capped && Settings.AiSpeedCapKph>0) SpeedCap=Settings.AiSpeedCapKph;
                SpeedCap=FMath::Clamp(SpeedCap,100,173);
            }
            if (bSpectateMode) Chassis->SetNotifyRigidBodyCollision(true);
            if (AutoLapGoal>0 && !bSpectateMode) StartRecording();
            UE_LOG(LogTemp,Display,TEXT("TOUR AI enabled, mode=%s lap goal=%d (0 = unlimited), cap=%d (0 = uncapped), driver=%s, difficulty=%s, personality=%s"),
                *TourMenu::RaceModeId(ActiveRaceMode),AutoLapGoal,SpeedCap,Racer ? TEXT("racing") : TEXT("benchmark"),
                TourDrive::DifficultyName(ToDriverDifficulty(Settings.AiDifficulty)),
                TourDrive::PersonalityName(DriverIdentity.Personality));
        }
    }
    if ((bStraightTest && (!bStraight || !bUltra)) || (bStraight && (bTest || bProbe || bPhoto || bLapTest || bAutoDrive)))
    {
        UE_LOG(LogTemp,Error,TEXT("TourStraightTest needs -TourStraight and Ultra. Do not combine straight and circuit modes."));
        FPlatformMisc::RequestExitWithStatus(false,1);
        return;
    }
    if (!GIsEditor && IsManualDrive() && !bStraight && !FParse::Param(CmdLine,TEXT("TourGroundCheck")))
    {
        bool bManualReplay=false;
#if WITH_DEV_AUTOMATION_TESTS
        bManualReplay=FParse::Param(CmdLine,TEXT("TourManualReplay")) && FParse::Param(CmdLine,TEXT("nullrhi"));
        if (bManualReplay) ManualReplay.Emplace();
#endif
        Chassis->SetNotifyRigidBodyCollision(true);
        ManualLog.Open(bManualReplay);
    }
    if (bUltra) BeginPowerLog();

    RaceCars.Add(this);
    CarIdentities.Add(DriverIdentity);
    if (GridSpec.Num()>1 && !bStraight)
    {
        Chassis->SetNotifyRigidBodyCollision(true);
        SpawnGridParticipants(GridSpec);
    }

    UE_LOG(LogTemp,Display,TEXT("TOUR drivetrain=%s"),bUltra ? CarSpec.DriveLog : TEXT("Legacy"));
    UE_LOG(LogTemp,Display,TEXT("TOUR ready, body=%d mass=%.1f raceMode=%s cars=%d"),
        IsValid(Body.Get()),Chassis->GetMass(),*TourMenu::RaceModeId(ActiveRaceMode),RaceCars.Num());
}

void ATourDriver::InitParticipantCar(const TourRace::FGridSlotSpec& Slot,
    TSharedPtr<const FTourTiles> SharedTiles,
    const TourSettings::FTourSettings& SessionSettings,
    int32 SessionLapGoal, int32 SessionSpeedCap, bool /*bForceHighDiff*/)
{
    bParticipantCar=true;
    bMenu=false;
    bAutoDrive=true;
    bRunning=false;
    bRecovering=bWrongWay=bInspect=false;
    Time=0.;
    AutoLapGoal=SessionLapGoal;
    SpeedCap=SessionSpeedCap;
    Collisions=0; CarContacts=0; SevereCarCollisions=0; LastCarContactTime=-10.;
    LastImpactAudioTime=-10.; LastGlobalImpactAudioTime=-10.; LastGlobalImpactIntensity=0.f;
    LostContactFrames=0; MaxDeviation=0.; PeakSpeed=0.;
    PeakThrottle=PeakBrake=Leftmost=Rightmost=0.f;
    LastProgress=StalledSeconds=0.;
    LastKerb=0.;
    LastSoundFrame={};
    RacecraftMemory={};
    CurrentRacecraftState=TourRace::ERacecraftState::FreeAir;
    RaceStats.Reset();
    Settings=SessionSettings;
    ActiveGridSlot=Slot;
    DriverIdentity=Slot.Identity;
    if (SessionOwner)
    {
        Circuit=SessionOwner->Circuit;
        Route=SessionOwner->Route;
        ActiveRaceMode=SessionOwner->ActiveRaceMode;
        Menu=SessionOwner->Menu;
    }

    FWorldDelegates::OnWorldPostActorTick.AddUObject(this,&ATourDriver::PoseWheels);
    const FTransform SlotTx=TourRace::ComputeGridTransform(Route,ActiveGridSlot,Grid.Z);
    SetActorLocationAndRotation(SlotTx.GetLocation(),SlotTx.GetRotation().Rotator(),
        false,nullptr,ETeleportType::TeleportPhysics);
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    Chassis->SetNotifyRigidBodyCollision(true);

    const TourMenu::FVehicleEntry& CarMenuEntry=FindMenuVehicleEntry(DriverIdentity.VehicleId,Menu);
    const TourVehicleRegistry::FVehicleEntry* RequestedCar=TourVehicleRegistry::Find(CarMenuEntry.RegistryId);
    Body=GetWorld()->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(),SlotTx,this);
    if (Body)
    {
        Body->SetRequestedVehicle(RequestedCar);
        Body->FinishSpawning(SlotTx);
        Body->AttachToActor(this,FAttachmentTransformRules::SnapToTargetNotIncludingScale);
    }
    if (Body) ActiveCar=&Body->Vehicle();
    const auto& CarSpec=Vehicle();
    bGT3=CarSpec.bGT3();
    if (Body)
    {
        if (const TourMenu::FPaintVariant* Paint=FindMenuPaintVariant(CarMenuEntry,DriverIdentity.PaintId))
        {
            Body->SetPaintVariant(Paint->Color,Paint->Metallic,Paint->Roughness,Paint->Coat,Paint->CoatRoughness);
            DriverIdentity.AccentColor=Paint->Color;
        }
    }
    const bool bLegacy=FParse::Param(FCommandLine::Get(),TEXT("TourLegacy"));
    bUltra=Body && (bGT3 || ((&Body->Layout()==&SU7Layout) && !bLegacy));
    Instruments.ResetRun();
    Instruments.DisplayRedline=CarSpec.RedlineRpm;
    LastSoundFrame={};
    LastSoundFrame.Profile=bGT3 ? TourSound::EVehicleProfile::GT3_V10 : TourSound::EVehicleProfile::EV_SU7Ultra;
    LastSoundFrame.RedlineRpm=Instruments.DisplayRedline;
    LastSoundFrame.Rpm=Instruments.Rpm;
    if (!CarSpec.CollisionExtentCm.IsZero()) Chassis->SetBoxExtent(CarSpec.CollisionExtentCm,false);
    else Chassis->SetBoxExtent(FVector(244,98,33),false);
    Powertrain={};
    Battery={};
    ApplyPhysicsSettings(false);
    Chassis->SetMassOverrideInKg(NAME_None,bUltra ? TireState.Profile.MassKg : Mass);
    if (bUltra) Chassis->SetLinearDamping(0.f);

    if (auto* Shadow=FTourLookDev::AttachCarGroundingShadow(Body.Get()))
    {
        const auto& Layout=Body->Layout();
        const double Stretch=Layout.Base()/KestrelLayout.Base();
        Shadow->SetRelativeScale3D(FVector(1.,Layout.HalfTrack/KestrelLayout.HalfTrack,Stretch));
        Shadow->SetRelativeLocation(FVector((Layout.Front-Layout.Rear)*.5-3.*Stretch,0.,-50.));
    }

    if (bUltra && Circuit) ContactSim=MakeShared<FTourContactSim>(*this,MoveTemp(SharedTiles));
    Lap.ResetGridSlot(ActiveGridSlot.StationOffsetM*100.,Route.Length);
    TrackLimits.Reset();

    TourDrive::FVehicleEnvelope CarEnv;
    if (bGT3) CarEnv.UseGT3(GripScale,TireState);
    else if (bUltra) CarEnv.UseUltra(GripScale,bPhysicsCompat,*Settings.BrakeMode);
    else CarEnv.Mass=Mass;
    CarEnv.HalfWidth=FMath::Max(CarEnv.HalfWidth,.01*Chassis->GetScaledBoxExtent().Y);
    const TourDrive::EAIDifficulty Diff=ToDriverDifficulty(Settings.AiDifficulty);
    Racer.Emplace().Plan(Route,CarEnv,SpeedCap,Diff,DriverIdentity.Personality);

    UE_LOG(LogTemp,Display,TEXT("TOUR RACE participant car=%d grid=P%d driver=%s vehicle=%s paint=%s personality=%s station=%.1f m lat=%.2f m"),
        DriverIdentity.CarIndex,DriverIdentity.GridSlot+1,*DriverIdentity.DisplayName,*DriverIdentity.VehicleId,
        *DriverIdentity.PaintId,TourDrive::PersonalityName(DriverIdentity.Personality),
        ActiveGridSlot.StationOffsetM,ActiveGridSlot.LateralOffsetM);
}

void ATourDriver::SpawnGridParticipants(const TArray<TourRace::FGridSlotSpec>& GridSpec)
{
    if (!GetWorld() || GridSpec.Num()<=1) return;
    const TSharedPtr<const FTourTiles> SharedTiles=ContactSim ? ContactSim->GetTiles() : nullptr;
    const int32 AiCap=Settings.AiSpeedCapKph>0 ? FMath::Clamp(Settings.AiSpeedCapKph,100,173) : 0;
    int32 ParsedCap=AiCap;
    if (FParse::Value(FCommandLine::Get(),TEXT("TourCap="),ParsedCap))
        ParsedCap=FMath::Max(100,ParsedCap);

    for (int32 I=1; I<GridSpec.Num(); ++I)
    {
        const FTransform SlotTx=TourRace::ComputeGridTransform(Route,GridSpec[I],Grid.Z);
        FActorSpawnParameters Params;
        Params.Owner=this;
        Params.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        ATourDriver* Car=GetWorld()->SpawnActorDeferred<ATourDriver>(ATourDriver::StaticClass(),SlotTx,this,nullptr,
            ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
        if (!Car) continue;
        Car->bParticipantCar=true;
        Car->SessionOwner=this;
        Car->FinishSpawning(SlotTx);
        Car->AddTickPrerequisiteActor(this);
        Car->InitParticipantCar(GridSpec[I],SharedTiles,Settings,AutoLapGoal,ParsedCap,false);
        RaceCars.Add(Car);
        CarIdentities.Add(Car->DriverIdentity);
    }
    UpdateRaceSession(1.f/60.f);
    UE_LOG(LogTemp,Display,TEXT("TOUR RACE GRID ready mode=%s cars=%d"),
        *TourMenu::RaceModeId(ActiveRaceMode),RaceCars.Num());
}

void ATourDriver::DestroyGridParticipants()
{
    for (int32 I=1; I<RaceCars.Num(); ++I)
    {
        if (ATourDriver* Car=RaceCars[I].Get())
        {
            if (IsValid(Car) && !Car->IsActorBeingDestroyed())
                Car->Destroy();
        }
    }
    RaceCars.Reset();
    CarIdentities.Reset();
    CarTrackStates.Reset();
    Standings.Reset();
    FocusCarIndex=0;
    LastAudioRivalIndices.Reset();
}

void ATourDriver::MenuSetRaceMode(TourMenu::ERaceMode Mode)
{
    TourMenu::SetRaceMode(Menu,Mode);
    SyncMenuStage(true);
}

void ATourDriver::MenuMoveRaceMode(int32 Delta)
{
    TourMenu::MoveRaceMode(Menu,Delta);
    SyncMenuStage(true);
}

void ATourDriver::CycleMenuDifficulty()
{
    if (Menu.RaceMode!=TourMenu::ERaceMode::Solo)
        TourSettings::AdjustValue(Settings,TourSettings::ESettingId::AiDifficulty,1);
}

void ATourDriver::MenuSetAICount(int32 Count)
{
    TourMenu::SetAICount(Menu,Count);
    SyncMenuStage(true);
}

void ATourDriver::MenuMoveAICount(int32 Delta)
{
    TourMenu::MoveAICount(Menu,Delta);
    SyncMenuStage(true);
}

const ATourDriver* ATourDriver::GetFocusedCar() const
{
    if (RaceCars.IsValidIndex(FocusCarIndex) && IsValid(RaceCars[FocusCarIndex]))
        return RaceCars[FocusCarIndex].Get();
    return this;
}

ATourDriver* ATourDriver::GetFocusedCarMutable()
{
    if (RaceCars.IsValidIndex(FocusCarIndex) && IsValid(RaceCars[FocusCarIndex]))
        return RaceCars[FocusCarIndex].Get();
    return this;
}

ATourDriver* ATourDriver::GetRaceCar(int32 Index) const
{
    return (RaceCars.IsValidIndex(Index) && IsValid(RaceCars[Index])) ? RaceCars[Index].Get() : nullptr;
}

int32 ATourDriver::GetCarRank(int32 CarIndex) const
{
    for (const auto& Entry : Standings)
        if (Entry.CarIndex==CarIndex) return Entry.Rank;
    return 1;
}

void ATourDriver::SetFocusCar(int32 Index)
{
    if (RaceCars.Num()<=0) return;
    const int32 Clamped=TourMenu::WrapIndex(Index,RaceCars.Num());
    if (Clamped==FocusCarIndex) return;
    if (!IsValid(RaceCars[Clamped])) return;
    FocusCarIndex=Clamped;
    const FTourChaseCamera::EView PreservedView=Chase.View;
    Chase.Reset();
    Chase.View=PreservedView;
    if (APlayerController* PC=Cast<APlayerController>(GetController()))
        if (PC->PlayerCameraManager)
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
    if (DriveSound) DriveSound->ResetDrive();
    LastAudioRivalIndices.Reset();
    const ATourDriver* Focus=GetFocusedCar();
    UE_LOG(LogTemp,Display,TEXT("TOUR SPECTATE focus car=%d/%d driver=%s personality=%s"),
        FocusCarIndex,RaceCars.Num(),*Focus->DriverIdentity.DisplayName,
        TourDrive::PersonalityName(Focus->DriverIdentity.Personality));
}

void ATourDriver::CycleFocusCar(int32 Delta)
{
    if (RaceCars.Num()<=1 || Delta==0) return;
    if (Standings.Num()==RaceCars.Num())
    {
        int32 CurrentRankIdx=INDEX_NONE;
        for (int32 I=0; I<Standings.Num(); ++I)
        {
            if (Standings[I].CarIndex==FocusCarIndex)
            {
                CurrentRankIdx=I;
                break;
            }
        }
        if (CurrentRankIdx!=INDEX_NONE)
        {
            const int32 NextRankIdx=TourMenu::WrapIndex(CurrentRankIdx+Delta,Standings.Num());
            SetFocusCar(Standings[NextRankIdx].CarIndex);
            return;
        }
    }
    SetFocusCar(FocusCarIndex+Delta);
}

void ATourDriver::UpdateRaceSession(float Dt)
{
    if (RaceCars.Num()<=1 || Route.Length<=0.) return;
    const double TrackLengthM=Route.Length*.01;
    CarTrackStates.SetNum(RaceCars.Num());
    TArray<int32> CarEdges;
    CarEdges.SetNumZeroed(RaceCars.Num());

    for (int32 I=0; I<RaceCars.Num(); ++I)
    {
        ATourDriver* Car=RaceCars[I].Get();
        TourRace::FCarTrackState& St=CarTrackStates[I];
        St={};
        St.CarIndex=I;
        if (!IsValid(Car) || !Car->Chassis) continue;
        const FVector Pos=Car->GetActorLocation();
        const FVector Vel=Car->Chassis->GetPhysicsLinearVelocity()*.01;
        const auto Proj=Route.Project(FVector2D(Pos));
        CarEdges[I]=Proj.Edge;
        St.StationM=Proj.Along*.01;
        St.LateralM=FVector2D::CrossProduct(Proj.Tangent,FVector2D(Pos)-Proj.Point)*.01;
        St.SpeedMps=FMath::Max(0.,FVector2D(Vel)|Proj.Tangent);
        const FVector Ext=Car->Chassis->GetScaledBoxExtent()*.01;
        St.HalfLengthM=FMath::Max(1.8,Ext.X);
        St.HalfWidthM=FMath::Max(.85,Ext.Y);
        St.LapCount=Car->Lap.Count;
        St.LapProgressM=Car->Lap.Progress*.01;
        St.TotalProgressM=Car->Lap.Count*TrackLengthM+St.LapProgressM;
        St.bLapValid=Car->Lap.bValid;
        St.bRecovering=Car->bRecovering;
        St.RacecraftState=Car->CurrentRacecraftState;
    }

    TourRace::ComputeStandings(CarTrackStates,CarIdentities,Standings,TrackLengthM);

    for (int32 I=0; I<RaceCars.Num(); ++I)
    {
        ATourDriver* Car=RaceCars[I].Get();
        if (!IsValid(Car) || !Car->Racer) continue;
        const int32 Edge=CarEdges[I];
        const double PlanLatM=Car->Racer->SamplePlannedLateralOffsetM(Edge);
        const double HalfWM=Car->Racer->SampleHalfWidthM(Edge);
        // Look ahead across 25..85 m to detect upcoming corner turn direction for passing/defending choice.
        double UpcomingK=0.;
        for (double DistM : {25., 55., 85.})
        {
            const double K=Car->Racer->SampleSignedCurvatureAhead(Edge,DistM);
            if (FMath::Abs(K)>FMath::Abs(UpcomingK)) UpcomingK=K;
        }
        const TourRace::FRacecraftDecision Decision=TourRace::EvaluateRacecraft(
            CarTrackStates[I],CarTrackStates,TrackLengthM,HalfWM,PlanLatM,UpcomingK,
            Car->Racer->PersonalityProfile,Dt,Car->RacecraftMemory);
        Car->Racer->SetRacecraftInput(Decision.DriverInput);
        Car->CurrentRacecraftState=Decision.State;
        CarTrackStates[I].RacecraftState=Decision.State;
    }
}

void ATourDriver::ComputeAudioListener(FVector& OutPos, FRotator& OutRot, FVector& OutVelMps) const
{
    const ATourDriver* Focus=GetFocusedCar();
    if (!Focus)
    {
        OutPos=GetActorLocation();
        OutRot=GetActorRotation();
        OutVelMps=FVector::ZeroVector;
        return;
    }
    OutPos=Focus->GetActorLocation();
    OutRot=FRotator(0.,Focus->GetActorRotation().Yaw,0.);
    if (!bPhoto && !bInspect)
    {
        FVector Mount=Chase.Offset;
        if (Focus->Body && Chase.View==FTourChaseCamera::EView::Hood)
            Mount.Z+=Focus->Body->RearSightlineLift()*FMath::SmoothStep(95.,155.,FMath::Abs(Chase.Aim.Yaw));
        Mount*=Focus->Vehicle().CameraScale;
        Mount.Z+=float(Settings.HeightOffsetCm);
        OutPos=Focus->GetActorLocation()+OutRot.RotateVector(Mount);
        OutRot=OutRot+Chase.Aim;
    }
    else if (Camera)
    {
        OutPos=Camera->GetComponentLocation();
        OutRot=Camera->GetComponentRotation();
    }
    OutVelMps=(Focus->Chassis) ? (Focus->Chassis->GetPhysicsLinearVelocity()*.01) : FVector::ZeroVector;
    if (!FMath::IsFinite(OutVelMps.X) || !FMath::IsFinite(OutVelMps.Y) || !FMath::IsFinite(OutVelMps.Z))
        OutVelMps=FVector::ZeroVector;
}

void ATourDriver::TriggerImpactAudio(const FVector& WorldLocation, TourSound::EImpactMaterial Material,
    float Intensity, float Scrape)
{
    if (!DriveSound || !FMath::IsFinite(Intensity) || !FMath::IsFinite(Scrape) ||
        !FMath::IsFinite(WorldLocation.X) || !FMath::IsFinite(WorldLocation.Y) || !FMath::IsFinite(WorldLocation.Z))
        return;
    const float ClampedIntensity=FMath::Clamp(Intensity,0.f,1.f);
    if (ClampedIntensity<=.02f) return;

    // Anti-flood cooldown across simultaneous multi-car contacts; allow stronger hits to cut through.
    if (Time-LastGlobalImpactAudioTime<.035 && ClampedIntensity<=LastGlobalImpactIntensity*1.15f)
        return;

    FVector ListenerPos, ListenerVelMps;
    FRotator ListenerRot;
    ComputeAudioListener(ListenerPos,ListenerRot,ListenerVelMps);
    const FVector DeltaM=(WorldLocation-ListenerPos)*.01;
    const double DistM=DeltaM.Size();
    if (!FMath::IsFinite(DistM) || DistM>145.) return;

    const FVector CamRight=FRotationMatrix(ListenerRot).GetScaledAxis(EAxis::Y);
    const float Pan=float(FMath::Clamp((DeltaM|CamRight)/FMath::Max(DistM,1.5),-1.,1.));

    TourSound::FImpactEvent Ev;
    Ev.Material=Material;
    Ev.Intensity=ClampedIntensity;
    Ev.Pan=Pan;
    Ev.DistanceM=float(DistM);
    Ev.Scrape=FMath::Clamp(Scrape,0.f,1.f);
    DriveSound->TriggerImpact(Ev);
    LastGlobalImpactAudioTime=Time;
    LastGlobalImpactIntensity=ClampedIntensity;
}

void ATourDriver::PublishFocusedAudio()
{
    const ATourDriver* Focus=GetFocusedCar();
    if (!Focus) return;
    TourSound::FFrame Sound=Focus->LastSoundFrame;
    Sound.Hood=!bInspect && Chase.View==FTourChaseCamera::EView::Hood;
    Sound.Far=bInspect || Chase.View==FTourChaseCamera::EView::Far;
    Sound.NumRivals=0;

    if (RaceCars.Num()>1)
    {
        FVector ListenerPos, ListenerVelMps;
        FRotator ListenerRot;
        ComputeAudioListener(ListenerPos,ListenerRot,ListenerVelMps);
        const FRotationMatrix CamMat(ListenerRot);
        const FVector CamFwd=CamMat.GetScaledAxis(EAxis::X);
        const FVector CamRight=CamMat.GetScaledAxis(EAxis::Y);

        struct FRivalCandidate
        {
            int32 CarIndex=0;
            const ATourDriver* Car=nullptr;
            double DistM=0.;
            double ScoreDistM=0.;
            FVector DeltaM=FVector::ZeroVector;
        };
        TArray<FRivalCandidate,TInlineAllocator<16>> Candidates;
        constexpr double MaxRivalDistM=148.;
        constexpr double HysteresisBonusM=4.;

        for (int32 I=0; I<RaceCars.Num(); ++I)
        {
            const ATourDriver* Car=RaceCars[I].Get();
            if (!IsValid(Car) || Car==Focus || !Car->Chassis) continue;
            const FVector DeltaM=(Car->GetActorLocation()-ListenerPos)*.01;
            const double DistM=DeltaM.Size();
            if (!FMath::IsFinite(DistM) || DistM>MaxRivalDistM) continue;
            const bool bWasActive=LastAudioRivalIndices.Contains(I);
            Candidates.Add({I, Car, DistM, bWasActive ? (DistM-HysteresisBonusM) : DistM, DeltaM});
        }
        Candidates.Sort([](const FRivalCandidate& A, const FRivalCandidate& B)
        {
            return A.ScoreDistM<B.ScoreDistM;
        });

        LastAudioRivalIndices.Reset();
        const int32 Selected=FMath::Min(Candidates.Num(),TourSound::MaxRivals);
        Sound.NumRivals=uint8(Selected);
        for (int32 S=0; S<Selected; ++S)
        {
            const FRivalCandidate& C=Candidates[S];
            LastAudioRivalIndices.Add(C.CarIndex);
            const ATourDriver* Car=C.Car;
            const TourSound::FFrame& Src=Car->LastSoundFrame;
            const FVector Dir=(C.DistM>1.e-3) ? (C.DeltaM/C.DistM) : CamFwd;
            FVector RivalVelMps=Car->Chassis->GetPhysicsLinearVelocity()*.01;
            if (!FMath::IsFinite(RivalVelMps.X) || !FMath::IsFinite(RivalVelMps.Y) || !FMath::IsFinite(RivalVelMps.Z))
                RivalVelMps=FVector::ZeroVector;

            TourSound::FRivalFrame& Dst=Sound.RivalSlots[S];
            Dst={};
            Dst.CarIndex=C.CarIndex;
            Dst.Profile=Src.Profile;
            Dst.DistanceM=float(C.DistM);
            Dst.Pan=float(FMath::Clamp((C.DeltaM|CamRight)/FMath::Max(C.DistM,1.5),-1.,1.));
            Dst.FrontDot=float(FMath::Clamp(Dir|CamFwd,-1.,1.));
            Dst.ExhaustDot=float(FMath::Clamp(Dir|Car->GetActorForwardVector(),-1.,1.));
            // Positive closing velocity (approaching) raises Doppler pitch; negative (receding) lowers it.
            Dst.RadialVelMps=float(FMath::Clamp(-((RivalVelMps-ListenerVelMps)|Dir),-95.,95.));
            Dst.SpeedKph=Src.SpeedKph;
            Dst.Rpm=Src.Rpm;
            Dst.RedlineRpm=Src.RedlineRpm;
            Dst.Throttle=Src.Throttle;
            Dst.Gear=Src.Gear;
            Dst.bPhysicsGearbox=Src.bPhysicsGearbox;
            Dst.PhysicsShiftCut=Src.PhysicsShiftCut;
            Dst.PhysicsBlip=Src.PhysicsBlip;
            Dst.bPhysicsLimiter=Src.bPhysicsLimiter;
            Dst.MotorRpm=Src.MotorRpm;
            Dst.MotorLoad=Src.MotorLoad;
            Dst.RegenLoad=Src.RegenLoad;
            Dst.TireScrub=Src.Road.Scrub;
            Dst.Kerb=Src.Road.Kerb;
        }
    }

    LastAudioFocusCarIndex=FocusCarIndex;
    LastAudioRpm=Sound.Rpm;
    if (DriveSound) DriveSound->Publish(Sound);
}

void ATourDriver::CheckMultiCarCompletion()
{
    if (bMultiCarFinished || !IsSpectatorSession() || AutoLapGoal<=0 || RaceCars.Num()<=1) return;
    bool bAllDone=true;
    bool bAnyFailed=false;
    for (ATourDriver* Car : RaceCars)
    {
        if (!IsValid(Car)) { bAnyFailed=true; continue; }
        if (Car->Lap.Count<AutoLapGoal) bAllDone=false;
        if (!Car->Lap.bValid || Car->Collisions>0 || Car->SevereCarCollisions>0
            || Car->LostContactFrames>0 || Car->MaxDeviation>=600.)
            bAnyFailed=true;
    }
    const bool bTimedOut=Time>420.*AutoLapGoal;
    if (!bAllDone && !bAnyFailed && !bTimedOut) return;

    bMultiCarFinished=true;
    bool bOk=bAllDone && !bAnyFailed && !bTimedOut;
    for (int32 I=0; I<RaceCars.Num(); ++I)
    {
        const ATourDriver* Car=RaceCars[I].Get();
        if (!IsValid(Car)) continue;
        const auto& S=Car->RaceStats;
        const bool bCarControls=Car->PeakThrottle>.5f && Car->PeakBrake>.05f
            && Car->Leftmost<-.05f && Car->Rightmost>.05f;
        if (!bCarControls) bOk=false;
        UE_LOG(LogTemp,Display,
            TEXT("TOUR MULTI AI CAR[%d] rank=%d driver=%s personality=%s laps=%d last=%.3fs best=%.3fs maxKph=%.1f maxErr=%.2fm contactLoss=%d walls=%d carContacts=%d severe=%d trailFrac=%.3f trailShare=%.3f steerRms=%.3f abbeyBrk=%.1fm brookBrk=%.1fm brookMin=%.1f stoweBrk=%.1fm stoweMin=%.1f stoweExit=%.1f rcActive=%d sideBySide=%d overtake=%d defend=%d offComp=%d maxRcOff=%.2fm"),
            I,GetCarRank(I),*Car->DriverIdentity.DisplayName,TourDrive::PersonalityName(Car->DriverIdentity.Personality),
            Car->Lap.Count,Car->Lap.Last,Car->Lap.Best,Car->PeakSpeed,Car->MaxDeviation*.01,
            Car->LostContactFrames,Car->Collisions,Car->CarContacts,Car->SevereCarCollisions,
            S.TrailBrakeFraction(),S.MeanTrailBrakeShare(),S.SteerRateRms(),
            S.AbbeyBrakeStartM,S.BrooklandsBrakeStartM,S.BrooklandsMinKph<900.?S.BrooklandsMinKph:0.,
            S.StoweBrakeStartM,S.StoweMinKph<900.?S.StoweMinKph:0.,S.StoweExitKph,
            S.RacecraftActiveSamples,S.SideBySideSamples,S.OvertakeSamples,S.DefendSamples,
            S.OffLineCompSamples,S.MaxRacecraftOffsetAbsM);
    }
    UE_LOG(LogTemp,Display,TEXT("TOUR MULTI AI %s cars=%d goalLaps=%d time=%.3f s"),
        bOk?TEXT("PASS"):TEXT("FAIL"),RaceCars.Num(),AutoLapGoal,Time);
    FPlatformMisc::RequestExitWithStatus(false,bOk?0:1);
}

void ATourDriver::TickParticipantCar(float Dt)
{
    if (!Body || Dt<=0.f || !Racer) return;
    Time+=Dt;
    const FTransform T=GetActorTransform();
    const FVector Position=T.GetLocation(), Forward=GetActorForwardVector();
    const FVector Velocity=Chassis->GetPhysicsLinearVelocity()*.01;
    const TourDrive::FProjection Road=Route.Project(FVector2D(Position));
    bWrongWay=(FVector2D(Velocity)|Road.Tangent)<-3.;
    Speed=Velocity.Size2D()*3.6;
    const double MaxLockDeg=bGT3 ? 26.0 : 31.0;
    const double PeakAlphaDeg=FMath::RadiansToDegrees(TireState.Params.PeakSlipAngle);
    const double EstMaxLatMps2=(bGT3 ? 2.05 : 1.55)*9.81;
    const float Limit=(bUltra && !bPhysicsCompat)
        ? float(TourSteering::PhysicalSteerLimitDeg(Velocity.Size2D(),
            bGT3 ? TireState.Profile.WheelbaseM : 3.0, MaxLockDeg, PeakAlphaDeg, EstMaxLatMps2))
        : FMath::Clamp(33.0/(1.f+.00053f*Speed*Speed),bUltra ? .35 : 3.,33.0);

    if (bUltra && !bGT3)
    {
        Racer->Car.AvailableDCWatts=Battery.AvailableW(Dt);
        Racer->SetPowerBudget(Battery.AvailableW(1.0));
    }
    const auto& Layout=Body->Layout();
    float Input=0.f, Pedal=0.f, Brake=0.f;
    Racer->Drive(Dt,Road.Edge,FVector2D(Position),FVector2D(Forward),FVector2D(Velocity),
        Chassis->GetPhysicsAngularVelocityInRadians().Z,PreviousSlip,Layout.Rear,Layout.Base(),
        Limit,Input,Pedal,Brake,TargetSpeed);
    PeakThrottle=FMath::Max(PeakThrottle,Pedal);
    PeakBrake=FMath::Max(PeakBrake,Brake);
    PeakSpeed=FMath::Max(PeakSpeed,Speed);
    MaxDeviation=FMath::Max(MaxDeviation,Road.Distance);

    Steer=FMath::FInterpTo(Steer,Input*Limit,Dt,7.f);
    ThrottleInput=Pedal;
    BrakeInput=Brake;
    SteeringInput=FMath::Clamp(Steer/Limit,-1.f,1.f);
    bRunning|=Pedal>.05f || Speed>1.;
    bool OnRoad=true;
    {
        double WheelExcessCm[4]={0.,0.,0.,0.};
        const FVector2D Pos2D(Position.X,Position.Y);
        const FVector2D Fwd2D=FVector2D(Forward.X,Forward.Y).GetSafeNormal();
        const FVector2D Right2D(-Fwd2D.Y,Fwd2D.X);
        const double LongOff[4]={Layout.Front,Layout.Front,-Layout.Rear,-Layout.Rear};
        const double LatOff[4]={-Layout.HalfTrack,Layout.HalfTrack,-Layout.HalfTrack,Layout.HalfTrack};
        for (int32 I=0; I<4; ++I)
        {
            const FVector2D WheelPos=Pos2D+Fwd2D*LongOff[I]+Right2D*LatOff[I];
            const auto WP=Route.Project(WheelPos,Road.Edge);
            const double HalfW=TourCircuit::FLayout::Width(WP.Edge);
            const double SignedAcross=FVector2D::CrossProduct(WP.Tangent,WheelPos-WP.Point);
            const double KerbProbe=SignedAcross>=0. ? (HalfW+51.5) : -(HalfW+51.5);
            const bool bHasKerb=FTourChaseCamera::KerbAt(WP.Along,KerbProbe,HalfW)>.05;
            const double LegalEdge=HalfW+(bHasKerb ? TourDrive::FTrackLimits::KerbWidthCm : 0.)
                +TourDrive::FTrackLimits::TireTreadHalfCm;
            WheelExcessCm[I]=WP.Distance-LegalEdge;
        }
        if (bRunning) OnRoad=TrackLimits.Update(Dt,WheelExcessCm);
        else TrackLimits.Reset();
    }
    const int32 PreviousCount=Lap.Count;
    const double PreviousLapProgress=Lap.Progress;
    if (bRunning)
    {
        Lap.Advance(Dt,Road.Along,Route.Length,OnRoad);
        if (Lap.Count!=PreviousCount || Lap.Progress+Route.Length*.5<PreviousLapProgress)
            TrackLimits.Reset();
    }
    Leftmost=FMath::Min(Leftmost,SteeringInput);
    Rightmost=FMath::Max(Rightmost,SteeringInput);
    if (Lap.Count!=PreviousCount || Lap.Progress>=LastProgress+200.)
    {
        LastProgress=Lap.Progress;
        StalledSeconds=0.;
    }
    else StalledSeconds+=Dt;
    if (!Lap.bValid || Position.Z<-300. || StalledSeconds>5.)
    {
        if (!bRecovering)
            UE_LOG(LogTemp,Warning,TEXT("TOUR AI[%s] recovery station=%.1f m error=%.2f m stalled=%.2f s"),
                *DriverIdentity.ShortCode,Road.Along*.01,Road.Distance*.01,StalledSeconds);
        bRecovering=true;
        Lap.bValid=false;
    }
    else bRecovering=false;

    int32 Contacts=0;
    double MaxSlip=0.;
    double Kerb=0.;
    TourSound::FFrame Sound;
    Body->SetBrakeIntensity(BrakeInput);
    TourUltra::FContact Patches[4];
    double BeyondEdge[4]={}, WheelKerb[4]={};
    const double BodyKg=bUltra ? TireState.Profile.MassKg : Mass;
    const float Wetness=float((TireState.bBrakePackage&&TireState.BrakeControllerConfig.bWetMode)?1.:0.);
    const bool Scheduled=ContactSim && ContactSim->Begin(true,Road.Edge,{Pedal,Brake,Steer,GripScale,Wetness,0});
    if (Scheduled)
    {
        Contacts=ContactSim->Contacts;
        MaxSlip=ContactSim->Slip;
        Kerb=ContactSim->Kerb;
        for (int32 I=0; I<4; ++I)
        {
            Patches[I]=ContactSim->Patches[I];
            BeyondEdge[I]=ContactSim->Beyond[I];
            WheelKerb[I]=ContactSim->Amount[I];
        }
        if (ContactSim->SubstepsLast>0) SolverSubsteps=ContactSim->SubstepsLast;
    }
    LastKerb=Kerb;
    for (int32 I=0; I<4; ++I)
    {
        const auto& Patch=Patches[I];
        const double Static=BodyKg*9.81*(I<2?Layout.Rear:Layout.Front)/(2.*Layout.Base());
        const auto& Tire=Powertrain.Wheel[I];
        const FVector2D Force(Tire.LongitudinalN(),Tire.LateralN);
        Sound.Road.AddWheel(Patch.LoadN/Static,Patch.SlipAngleRad,Brake,
            BeyondEdge[I],WheelKerb[I],bUltra ? FMath::Abs(Powertrain.Wheel[I].SlipRatio) : -1.);
        Instruments.Tires[I].Update(Dt,Patch.LoadN/Static,Force.Size()/FMath::Max(1.,Tire.GripN),Patch.SlipAngleRad);
    }

    // Populate live HUD & audio telemetry snapshot for spectator focus switching.
    const double LongAccelMps2=(Powertrain.AppliedDriveN-Powertrain.BrakeN-Powertrain.DragN)/FMath::Max(100.,BodyKg);
    const double LatAccelMps2=Chassis->GetPhysicsAngularVelocityInRadians().Z*Velocity.Size2D();
    Instruments.LongitudinalG=FMath::FInterpTo(Instruments.LongitudinalG,LongAccelMps2/9.81,double(Dt),12.);
    Instruments.LateralG=FMath::FInterpTo(Instruments.LateralG,LatAccelMps2/9.81,double(Dt),12.);
    Instruments.BrakePressureFrontBar=Powertrain.BrakePressureFront;
    Instruments.BrakePressureRearBar=Powertrain.BrakePressureRear;
    Instruments.BrakePadFrontC=FMath::Max(Powertrain.Wheel[0].BrakePadC,Powertrain.Wheel[1].BrakePadC);
    Instruments.BrakeDiscFrontC=FMath::Max(Powertrain.Wheel[0].BrakeDiscSurfaceC,Powertrain.Wheel[1].BrakeDiscSurfaceC);
    Instruments.BrakeFluidC=FMath::Max(FMath::Max(Powertrain.Wheel[0].BrakeFluidC,Powertrain.Wheel[1].BrakeFluidC),
        FMath::Max(Powertrain.Wheel[2].BrakeFluidC,Powertrain.Wheel[3].BrakeFluidC));
    Instruments.BrakeFadeMin=Powertrain.BrakePadFadeMin;
    Instruments.bBrakeWarning=Powertrain.bBrakeWarning;
    Instruments.bBrakeAbs=Powertrain.bBrakeAbsActive;
    Instruments.bBrakeAssist=Powertrain.bBrakeAssistActive;
    Instruments.AbsMode=Powertrain.AbsMode ? Powertrain.AbsLevel : 0;
    Instruments.AssistPreset=Powertrain.AssistPreset;
    Instruments.LaunchStage=Powertrain.AssistLaunchStage;
    Instruments.bAssistTc=Powertrain.bAssistTcActive||Powertrain.AssistDriveCut>.01;
    Instruments.bAssistEsc=Powertrain.bAssistEscActive;
    Instruments.bAssistLaunch=Powertrain.bAssistLaunchActive;
    Instruments.bWheelLocked=Powertrain.WheelLockedCount>.5;
    Instruments.AssistDriveCut=Powertrain.AssistDriveCut;
    Instruments.AssistEscYawNm=Powertrain.AssistEscYawMomentNm;
    Instruments.AssistVectorBias=Powertrain.AssistVectorBias;
    Instruments.AssistLaunchScale=Powertrain.AssistLaunchScale;
    if (bGT3)
    {
        Instruments.Gear=Powertrain.Gear;
        Instruments.Rpm=Powertrain.EngineRpm>0. ? Powertrain.EngineRpm : Powertrain.Rpm[0];
        Instruments.ClutchEngagement=Powertrain.ClutchEngagement;
        Instruments.ShiftCut=Powertrain.ShiftCut;
        Instruments.ShiftBlip=Powertrain.ShiftBlip;
        Instruments.bLimiterActive=Powertrain.bLimiterActive;
        Instruments.bOverRevProtected=Powertrain.bOverRevProtected;
    }
    else Instruments.UpdateGear(Velocity.Dot(Forward)*3.6,Pedal);
    Instruments.UpdateSplit(Lap,Route.Length);

    Sound.Profile=bGT3 ? TourSound::EVehicleProfile::GT3_V10 : TourSound::EVehicleProfile::EV_SU7Ultra;
    Sound.SpeedKph=Speed;
    Sound.Gear=Instruments.Gear;
    Sound.Rpm=Instruments.Rpm;
    Sound.RedlineRpm=Instruments.DisplayRedline;
    Sound.Throttle=ThrottleInput;
    Sound.ForwardG=Instruments.LongitudinalG;
    Sound.bPhysicsGearbox=bGT3;
    Sound.PhysicsShiftCut=bGT3 ? float(FMath::Clamp(1.-Powertrain.ShiftCut,0.,1.)) : 0.f;
    Sound.PhysicsBlip=bGT3 ? float(Powertrain.ShiftBlip) : 0.f;
    Sound.bPhysicsLimiter=bGT3 && Powertrain.bLimiterActive;
    if (!bGT3)
    {
        const double MeanMotorRpm=(FMath::Abs(Powertrain.Rpm[0])+FMath::Abs(Powertrain.Rpm[1])+FMath::Abs(Powertrain.Rpm[2]))/3.;
        Sound.MotorRpm=float(MeanMotorRpm);
        Sound.MotorLoad=float(FMath::Clamp(Powertrain.DriveW/TourUltra::FSpec::PeakW,0.,1.));
        Sound.RegenLoad=float(FMath::Clamp(Powertrain.RegenW/TourUltra::FSpec::PeakRegenW,0.,1.));
    }
    LastSoundFrame=Sound;

    if (Contacts!=4) ++LostContactFrames;
    PreviousSlip=MaxSlip;
    RaceStats.Record(Dt,Lap.Count,Road.Along*.01,Speed,ThrottleInput,BrakeInput,SteeringInput,
        Racer->LastTelemetry,CurrentRacecraftState);
    if (Lap.Count!=PreviousCount)
    {
        UE_LOG(LogTemp,Display,TEXT("TOUR AI[%s] lap=%d time=%.3f s maxKph=%.1f maxError=%.3f m contactLoss=%d"),
            *DriverIdentity.ShortCode,Lap.Count,Lap.Last,PeakSpeed,MaxDeviation*.01,LostContactFrames);
    }
}

void ATourDriver::SyncMenuStage(bool bSave)
{
    MenuPreviewAt=Menu.Clock;
    if (TourMenu::GetVehicle(Menu).Paints.IsEmpty() || TourMenu::GetTrack(Menu).Variations.IsEmpty()) return;
    if (MenuStage) MenuStage->ApplyState(Menu);
    if (bSave && MenuPage==TourMenu::EPage::Home && !bMenuNoSave) TourMenu::SaveMenuState(Menu,MenuSettingsCommand);
}

void ATourDriver::HandleMenuCommand(TourMenu::EMenuCommand Command)
{
    switch (Command)
    {
        case TourMenu::EMenuCommand::Changed: SyncMenuStage(true); break;
        case TourMenu::EMenuCommand::Start: StartDriveFromMenu(); break;
        case TourMenu::EMenuCommand::Settings: MenuOpenSettings(); break;
        case TourMenu::EMenuCommand::Quit: MenuQuit(); break;
        default: break;
    }
}

void ATourDriver::OpenMenuPage(TourMenu::EPage Page)
{
    if (Page==TourMenu::EPage::Home || MenuPage!=TourMenu::EPage::Home) return;
    MenuRepeatKey=FKey();
    MenuBeforeEdit=Menu;
    DifficultyBeforeEdit=Settings.AiDifficulty;
    MenuPage=Page;
    bMenuDetails=false;
    MenuPreviewAt=Menu.Clock;
    MenuSetFocus(Page==TourMenu::EPage::Vehicle?TourMenu::EFocus::Paint:TourMenu::EFocus::MapView);
}

void ATourDriver::FinishMenuPage(bool bConfirm)
{
    if (MenuPage==TourMenu::EPage::Home) return;
    const double Clock=Menu.Clock;
    if (!bConfirm) { Menu=MenuBeforeEdit; Settings.AiDifficulty=DifficultyBeforeEdit; }
    Menu.Clock=Clock;
    Menu.Focus=MenuBeforeEdit.Focus;
    bMenuDetails=false;
    MenuRepeatKey=FKey();
    MenuPage=TourMenu::EPage::Home;
    SyncMenuStage(bConfirm);
}

void ATourDriver::MenuMoveFocus(int32 Delta)
{
    if (MenuPage==TourMenu::EPage::Home) TourMenu::MoveFocus(Menu,Delta);
    else MenuAdjust(Delta);
}
void ATourDriver::MenuAdjust(int32 Delta) { if (TourMenu::AdjustFocus(Menu,Delta)) SyncMenuStage(true); }
void ATourDriver::MenuActivate()
{
    if (MenuPage!=TourMenu::EPage::Home) FinishMenuPage(true);
    else if (Menu.Focus==int32(TourMenu::EFocus::Vehicle)) OpenMenuPage(TourMenu::EPage::Vehicle);
    else if (Menu.Focus==int32(TourMenu::EFocus::Track)) OpenMenuPage(TourMenu::EPage::Track);
    else HandleMenuCommand(TourMenu::ActivateFocus(Menu));
}
void ATourDriver::MenuSelectPaint(int32 Index) { TourMenu::SetPaint(Menu,Index); SyncMenuStage(true); }
void ATourDriver::MenuSetMapView(TourMenu::EMapView View) { TourMenu::SetMapView(Menu,View); SyncMenuStage(true); }
void ATourDriver::MenuSetFocus(TourMenu::EFocus Focus) { TourMenu::SetFocus(Menu,Focus); }
void ATourDriver::MenuOpenSettings() { TourMenu::OpenSettings(*this); }
void ATourDriver::MenuShowStatus(const FString& Text, double Seconds)
{
    Menu.Status=Text;
    Menu.StatusUntil=Menu.Clock+Seconds;
}

void ATourDriver::MenuQuit()
{
    if (APlayerController* PC=Cast<APlayerController>(GetController()))
        PC->ConsoleCommand(TEXT("quit"));
}

void ATourDriver::EnterMenu()
{
    if (bMenu) return;
    // Tear down any active multi-car grid and drive session before showing the menu.
    if (PerfOverlay) PerfOverlay->SetEnabled(false);
    DestroyGridParticipants();
    if (ContactSim) { ContactSim->Stop(); ContactSim.Reset(); }
#if WITH_DEV_AUTOMATION_TESTS
    if (Replay) { Replay->Stop(); Replay.Reset(); }
    GroundCheck.Reset();
    ManualReplay.Reset();
#endif
    if (DriveSound) { DriveSound->Stop(); DriveSound->DestroyComponent(); DriveSound=nullptr; }
    if (Body) { Body->Destroy(); Body=nullptr; }
    Racer.Reset();
    PowerLog.Reset();
    Telemetry.Reset();
    ManualLog.File.Reset();
    bMenu=true;
    MenuRepeatKey=FKey();
    MenuPage=TourMenu::EPage::Home;
    bMenuDetails=false;
    bMenuOverlay=false;
    bInputReady=false;
    bAutoDrive=bRunning=bInspect=bPhoto=false;
    bTest=bProbe=bLapTest=bStraightTest=false;
    ThrottleInput=BrakeInput=SteeringInput=0.f;
    Speed=0.;
    Lap.ResetRun(); TrackLimits.Reset(); Cue={}; Instruments.ResetRun(); Chase.Reset();
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    Chassis->SetSimulatePhysics(false);
    Chassis->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    SetActorLocationAndRotation(FVector(0,0,-100000),FRotator::ZeroRotator,false,nullptr,ETeleportType::TeleportPhysics);
    Camera->SetAbsolute(true,true,true);
    Camera->SetProjectionMode(ECameraProjectionMode::Orthographic);
    Camera->SetAutoCalculateOrthoPlanes(false);
    Camera->SetUpdateOrthoPlanes(false);
    // Keep VolumetricClouds visible for the sunlit glass-atrium showroom skylight;
    // ApplyMenuCamera() dynamically gates track rendering & camera post-process
    // between Home/Vehicle (off-screen circuit hidden) and live Circuit Select.
    MenuTrackShowcaseState.Reset();
    FTourLookDev::SetCloudsVisible(GetWorld(),Settings.bClouds);
    if (!MenuStage && GetWorld())
    {
        FActorSpawnParameters Params;
        Params.Owner=this;
        Params.SpawnCollisionHandlingOverride=ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        MenuStage=GetWorld()->SpawnActor<ATourMenuStage>(FVector(ATourMenuStage::MapOriginX,0.,0.),FRotator::ZeroRotator,Params);
    }
    Menu.Clock=0.;
    Menu.Status.Reset();
    Menu.StatusUntil=-1.;
    const TCHAR* Cmd=FCommandLine::Get();
    bMenuCapture=FParse::Param(Cmd,TEXT("TourMenuCapture"));
    bMenuBench=FParse::Value(Cmd,TEXT("TourMenuBench="),MenuBenchSeconds)&&MenuBenchSeconds>0.;
    bMenuNoSave=bMenuNoSave||bMenuCapture||bMenuBench||FParse::Param(Cmd,TEXT("TourNoMenuSave"));
    MenuShotDir=FPaths::ProjectSavedDir()/TEXT("MainMenu");
    FParse::Value(Cmd,TEXT("TourMenuShotDir="),MenuShotDir);
    MenuCaptureStep=0;
    MenuBenchStart=0.; MenuBenchFirst=0.; MenuBenchFrames=0; MenuBenchTimes.Reset();
    MenuBenchWarmFrames=0;
    SyncMenuStage(false);
    if (APlayerController* PC=Cast<APlayerController>(GetController()))
    {
        PC->bShowMouseCursor=true;
        PC->bEnableClickEvents=true;
        FInputModeGameAndUI Mode;
        Mode.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
        Mode.SetHideCursorDuringCapture(false);
        PC->SetInputMode(Mode);
    }
    UE_LOG(LogTemp,Display,TEXT("TOUR MENU open vehicle=%s paint=%s track=%s view=%s stage=%d"),
        *TourMenu::GetVehicle(Menu).Id,*TourMenu::GetPaint(Menu).Id,*TourMenu::GetTrack(Menu).Id,
        *TourMenu::MapViewId(Menu.MapView),MenuStage?1:0);
}

void ATourDriver::StartDriveFromMenu()
{
    if (!bMenu) return;
    bMenu=false;
    if (MenuStage) { MenuStage->Destroy(); MenuStage=nullptr; }
    Camera->SetProjectionMode(ECameraProjectionMode::Perspective);
    Camera->SetFieldOfView(80.f);
    Camera->SetOrthoWidth(0.f);
    Camera->SetOrthoNearClipPlane(0.f);
    Camera->SetOrthoFarClipPlane(0.f);
    Camera->SetAutoCalculateOrthoPlanes(true);
    Camera->SetUpdateOrthoPlanes(true);
    Camera->SetAbsolute(false,true,false);
    MenuTrackShowcaseState.Reset();
    FTourLookDev::ConfigureCameraPostProcess(Camera->PostProcessSettings);
    if (Circuit) Circuit->SetTrackRenderingVisible(true);
    FTourLookDev::SetCloudsVisible(GetWorld(),Settings.bClouds);
    bInputReady=false;
    SetActorLocationAndRotation(Grid,FRotator::ZeroRotator,false,nullptr,ETeleportType::TeleportPhysics);
    Chassis->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    Chassis->SetSimulatePhysics(true);
    if (APlayerController* PC=Cast<APlayerController>(GetController()))
    {
        PC->bShowMouseCursor=false;
        PC->bEnableClickEvents=false;
        PC->SetInputMode(FInputModeGameOnly().SetConsumeCaptureMouseDown(false));
    }
    UE_LOG(LogTemp,Display,TEXT("TOUR MENU start drive vehicle=%s paint=%s track=%s view=%s"),
        *TourMenu::GetVehicle(Menu).Id,*TourMenu::GetPaint(Menu).Id,*TourMenu::GetTrack(Menu).Id,
        *TourMenu::MapViewId(Menu.MapView));
    InitDrive();
}

void ATourDriver::ApplyMenuCamera()
{
    if (!MenuStage) return;
    float Aspect=16.f/9.f;
    if (GEngine && GEngine->GameViewport && GEngine->GameViewport->Viewport)
    {
        const FIntPoint Size=GEngine->GameViewport->Viewport->GetSizeXY();
        if (Size.X>0 && Size.Y>0) Aspect=float(Size.X)/float(Size.Y);
    }
    const bool bTrackShowcase=(MenuPage==TourMenu::EPage::Track);
    MenuStage->SetShowroomVisible(!bTrackShowcase);
    if (!MenuTrackShowcaseState.IsSet() || MenuTrackShowcaseState.GetValue()!=bTrackShowcase)
    {
        MenuTrackShowcaseState=bTrackShowcase;
        if (Circuit) Circuit->SetTrackRenderingVisible(bTrackShowcase);
        if (bTrackShowcase) FTourLookDev::ConfigureCameraPostProcess(Camera->PostProcessSettings);
        else FTourLookDev::ConfigureShowroomPostProcess(Camera->PostProcessSettings);
    }
    if (bTrackShowcase)
    {
        FVector Location; FRotator Rotation; float Fov=48.f;
        MenuStage->GetCircuitCameraView(Aspect,Location,Rotation,Fov);
        Camera->SetProjectionMode(ECameraProjectionMode::Perspective);
        Camera->SetAutoCalculateOrthoPlanes(true);
        Camera->SetUpdateOrthoPlanes(true);
        Camera->SetWorldLocationAndRotation(Location,Rotation);
        Camera->SetFieldOfView(Fov);
        return;
    }
    const FTransform& Hero=MenuStage->GetShowroomView();
    Camera->SetProjectionMode(ECameraProjectionMode::Perspective);
    Camera->SetWorldLocationAndRotation(Hero.GetLocation(),Hero.GetRotation());
    Camera->SetFieldOfView(2.f*FMath::RadiansToDegrees(FMath::Atan(.303f*FMath::Max(1.f,Aspect/1.778f))));
    Camera->PostProcessSettings.DepthOfFieldFocalDistance=1000.f;
}

void ATourDriver::RequestMenuShot(const FString& Name)
{
    if (MenuShotDir.IsEmpty()) return;
    IFileManager::Get().MakeDirectory(*MenuShotDir,true);
    const FString Path=FPaths::Combine(MenuShotDir,Name+TEXT(".png"));
    FScreenshotRequest::RequestScreenshot(Path,true,false);
    UE_LOG(LogTemp,Display,TEXT("TOUR MENU shot %s paint=%s focus=%d view=%s stageClock=%.2f"),
        *Path,*TourMenu::GetPaint(Menu).Id,Menu.Focus,*TourMenu::MapViewId(Menu.MapView),MenuStage?MenuStage->GetStageClock():0.);
}

void ATourDriver::TickMenu(float Dt)
{
    Menu.Clock+=Dt;
    APlayerController* PC=Cast<APlayerController>(GetController());
    if (!PC) return;

    // Scripted capture for documentation screenshots; never saves config.
    if (bMenuCapture)
    {
        using namespace TourMenu;
        struct FStep { EPage Page; int Paint; EMapView View; bool Details; const TCHAR* Name; };
        static const FStep Steps[]={
            {EPage::Home,0,EMapView::Orbit,false,TEXT("home")},
            {EPage::Vehicle,1,EMapView::Orbit,false,TEXT("vehicle")},
            {EPage::Vehicle,3,EMapView::Orbit,true,TEXT("vehicle-details")},
            {EPage::Track,0,EMapView::Orbit,false,TEXT("track")},
            {EPage::Track,0,EMapView::TopDown,false,TEXT("top-down")},
            {EPage::Track,0,EMapView::Cinematic,false,TEXT("cinematic")},
            {EPage::Track,0,EMapView::TopDown,true,TEXT("track-details")},
            {EPage::Home,0,EMapView::Orbit,false,TEXT("settings")},
            {EPage::Home,0,EMapView::Orbit,false,TEXT("credits")},
            {EPage::Home,0,EMapView::Orbit,false,TEXT("return")},
        };
        constexpr int32 StepCount=UE_ARRAY_COUNT(Steps);
        const double T0=.65, Period=1.15, Settle=.65;
        if (MenuCaptureStep<StepCount*2)
        {
            const int32 I=MenuCaptureStep/2;
            const bool bApply=(MenuCaptureStep%2)==0;
            const double Due=T0+I*Period+(bApply?0.:Settle);
            if (Menu.Clock>=Due)
            {
                if (bApply)
                {
                    if (IsSettingsOpen()) CloseSettings();
                    FinishMenuPage(false);
                    MenuSetFocus(I>=7?EFocus::Settings:EFocus::Start);
                    OpenMenuPage(Steps[I].Page);
                    bMenuDetails=Steps[I].Details;
                    TourMenu::SetPaint(Menu,Steps[I].Paint);
                    if (I==7 || I==8)
                    {
                        MenuOpenSettings();
                        SettingsMenu.MoveCategory((I==7?2:6)-SettingsMenu.Category);
                    }
                    TourMenu::SetMapView(Menu,Steps[I].View);
                    SyncMenuStage(false);
                }
                else RequestMenuShot(Steps[I].Name);
                ++MenuCaptureStep;
            }
        }
        else if (Menu.Clock>=T0+(StepCount-1)*Period+Settle+0.7)
        {
            FPlatformMisc::RequestExit(false);
            return;
        }
    }

    // Real-time frame-time benchmark for the live menu.
    if (bMenuBench)
    {
        const double Now=FPlatformTime::Seconds();
        if (MenuBenchStart<=0.) MenuBenchStart=Now;
        if (++MenuBenchWarmFrames>45)
        {
            if (MenuBenchFirst<=0.)
            {
                MenuBenchFirst=Now;
                MenuBenchTimes.Reset();
                MenuBenchFrames=0;
            }
            else
            {
                MenuBenchTimes.Add((Now-MenuBenchStart)*1000.);
            }
            ++MenuBenchFrames;
            if (Now-MenuBenchFirst>=MenuBenchSeconds && (MenuBenchFrames>=30 || Now-MenuBenchFirst>=12.0))
            {
                TArray<double> Sorted=MenuBenchTimes;
                Sorted.Sort();
                double Sum=0.;
                for (double V : MenuBenchTimes) Sum+=V;
                const double Avg=MenuBenchTimes.Num()?Sum/MenuBenchTimes.Num():0.;
                const double P99=Sorted.Num()?Sorted[FMath::Clamp(FMath::FloorToInt(Sorted.Num()*0.99),0,Sorted.Num()-1)]:0.;
                FIntPoint Size(0,0);
                if (GEngine && GEngine->GameViewport && GEngine->GameViewport->Viewport) Size=GEngine->GameViewport->Viewport->GetSizeXY();
                UE_LOG(LogTemp,Display,TEXT("TOUR MENU BENCH seconds=%.2f frames=%d avgMs=%.3f p99Ms=%.3f fps=%.2f viewport=%dx%d"),
                    Now-MenuBenchFirst,MenuBenchFrames,Avg,P99,Avg>0.?1000./Avg:0.,Size.X,Size.Y);
                FPlatformMisc::RequestExit(false);
                return;
            }
        }
        MenuBenchStart=Now;
        if (IsEngineExitRequested()) return;
        return;
    }
    if (IsEngineExitRequested()) return;
    if (bPendingWindowApply) { ApplyWindowResCommand(); bPendingWindowApply=false; }
    if (IsSettingsOpen())
    {
        Time+=Dt;
        if (SettingsStatusUntil>0 && Time>SettingsStatusUntil) SettingsStatus.Reset();
        if (PC->WasInputKeyJustPressed(EKeys::F1) || PC->WasInputKeyJustPressed(EKeys::Gamepad_Special_Right))
            CloseSettings();
        else HandleSettingsInput(PC);
        return;
    }
    if (bMenuOverlay) return;

    const auto Press=[PC](const FKey& Key) { return PC->WasInputKeyJustPressed(Key); };
    if (bMenuCapture) return;
    if (Press(EKeys::Escape)||Press(EKeys::Gamepad_FaceButton_Right))
    {
        if (MenuPage==TourMenu::EPage::Home) MenuQuit();
        else FinishMenuPage(false);
        return;
    }
    if (TourMenu::GetVehicle(Menu).Paints.IsEmpty() || TourMenu::GetTrack(Menu).Variations.IsEmpty()) return;
    // Repeat only the last navigation key. Never repeat a confirmation or a back action.
    auto Nav=[&](const FKey& Key)
    {
        if (Press(Key))
        {
            MenuRepeatKey=Key;
            MenuRepeatAt=Menu.Clock+.42;
            return true;
        }
        if (Key!=MenuRepeatKey || Menu.Clock<MenuRepeatAt || !PC->IsInputKeyDown(Key)) return false;
        MenuRepeatAt=Menu.Clock+.135;
        return true;
    };
    if (MenuPage!=TourMenu::EPage::Vehicle)
    {
        if (Press(EKeys::R)||Press(EKeys::Gamepad_FaceButton_Top)) { MenuMoveRaceMode(1); return; }
        if (Press(EKeys::N)||Press(EKeys::Gamepad_RightTrigger)) { MenuMoveAICount(1); return; }
        if (Press(EKeys::Gamepad_LeftTrigger)) { MenuMoveAICount(-1); return; }
        if (Press(EKeys::H)||Press(EKeys::Gamepad_RightThumbstick)) { CycleMenuDifficulty(); return; }
    }
    if (MenuPage!=TourMenu::EPage::Home)
    {
        if (Press(EKeys::Tab)||Press(EKeys::Gamepad_FaceButton_Left)) bMenuDetails=!bMenuDetails;
        else if (Press(EKeys::G)||(bEnableSettingsKey && Press(EKeys::F1))||Press(EKeys::Gamepad_Special_Right))
            MenuOpenSettings();
        else if (Press(EKeys::Enter)||Press(EKeys::SpaceBar)||Press(EKeys::Gamepad_FaceButton_Bottom)) FinishMenuPage(true);
        else if (Nav(EKeys::Up)||Nav(EKeys::W)||Nav(EKeys::Gamepad_DPad_Up)||
                 Nav(EKeys::Left)||Nav(EKeys::A)||Nav(EKeys::Gamepad_DPad_Left)) MenuAdjust(-1);
        else if (Nav(EKeys::Down)||Nav(EKeys::S)||Nav(EKeys::Gamepad_DPad_Down)||
                 Nav(EKeys::Right)||Nav(EKeys::D)||Nav(EKeys::Gamepad_DPad_Right)) MenuAdjust(1);
        else if (Press(EKeys::Q)||Press(EKeys::E)||Press(EKeys::Gamepad_LeftShoulder)||Press(EKeys::Gamepad_RightShoulder))
        {
            const int Delta=(Press(EKeys::Q)||Press(EKeys::Gamepad_LeftShoulder))?-1:1;
            if (MenuPage==TourMenu::EPage::Vehicle) TourMenu::MoveVehicle(Menu,Delta);
            else TourMenu::MoveTrack(Menu,Delta);
            SyncMenuStage(false);
        }
        return;
    }
    if (Nav(EKeys::Up)||Nav(EKeys::W)||Nav(EKeys::Gamepad_DPad_Up)) MenuMoveFocus(-1);
    else if (Nav(EKeys::Down)||Nav(EKeys::S)||Nav(EKeys::Gamepad_DPad_Down)) MenuMoveFocus(1);
    if (Nav(EKeys::Left)||Nav(EKeys::A)||Nav(EKeys::Gamepad_DPad_Left)) MenuAdjust(-1);
    else if (Nav(EKeys::Right)||Nav(EKeys::D)||Nav(EKeys::Gamepad_DPad_Right)) MenuAdjust(1);
    if (Press(EKeys::Tab))
    {
        const bool bLeft=Menu.Focus==int32(TourMenu::EFocus::Vehicle)||Menu.Focus==int32(TourMenu::EFocus::Paint);
        TourMenu::SetFocus(Menu,bLeft?TourMenu::EFocus::Track:TourMenu::EFocus::Vehicle);
    }
    if (Press(EKeys::Enter)||Press(EKeys::SpaceBar)||Press(EKeys::Gamepad_FaceButton_Bottom))
    {
        MenuActivate();
        if (!bMenu) return;
    }
    else if (Press(EKeys::G) || (bEnableSettingsKey && Press(EKeys::F1))) MenuOpenSettings();
    else if (Press(EKeys::Gamepad_Special_Right))
    {
        TourMenu::SetFocus(Menu,TourMenu::EFocus::Start);
        MenuActivate();
        if (!bMenu) return;
    }
    else if (Press(EKeys::Gamepad_LeftShoulder)) { TourMenu::SetFocus(Menu,TourMenu::EFocus::Vehicle); MenuAdjust(1); }
    else if (Press(EKeys::Gamepad_RightShoulder)) { TourMenu::SetFocus(Menu,TourMenu::EFocus::Track); MenuAdjust(1); }
}

void ATourDriver::EndPlay(const EEndPlayReason::Type Reason)
{
    if (PerfOverlay)
    {
        const TourPerf::FTourPerfOverlayStats& S = PerfOverlay->GetStats();
        if (PerfOverlay->IsEnabled() && S.bHasValidTiming && !GUsingNullRHI)
        {
            UE_LOG(LogTemp, Display,
                TEXT("TOUR perf overlay summary fps=%.1f low1pct=%.1f frameMs=%.2f gtMs=%.2f rtMs=%.2f rhiMs=%.2f gpuMs=%.2f gpuUtil=%.0f%% validUtil=%d vram=%.0f/%.0fMB validVram=%d src=%d mode=%s samples=%u"),
                S.FpsSmoothed, S.FpsOnePercentLow, S.FrameTimeMs, S.GameThreadMs, S.RenderThreadMs,
                S.RhiThreadMs, S.GpuTimeMs, S.GpuUtilPercent, S.bGpuUtilValid ? 1 : 0,
                S.VramUsedMb, S.VramBudgetMb, S.bVramValid ? 1 : 0, int32(S.GpuUtilSource), S.ModeTag, S.SampleCount);
        }
        PerfOverlay.Reset();
    }
    if (!bParticipantCar) DestroyGridParticipants();
#if WITH_DEV_AUTOMATION_TESTS
    if (Replay) Replay->Stop();
#endif
    if (ContactSim) ContactSim->Stop();
    if (Body && !Body->IsActorBeingDestroyed()) { Body->Destroy(); Body=nullptr; }
    if (MenuStage) { MenuStage->Destroy(); MenuStage=nullptr; }
    FWorldDelegates::OnWorldPostActorTick.RemoveAll(this);
    ManualLog.File.Reset();
    Super::EndPlay(Reason);
}

void ATourDriver::PoseWheels(UWorld* World,ELevelTick TickType,float Dt)
{
    if (GetWorld()!=World || !IsValid(Body)) return;
    if (ContactSim) ContactSim->Finish(Dt);
    if (ManualLog.Pending>0.f)
    {
        RecordManual(TEXT("sample"),ManualLog.Pending,ContactSim->Contacts,ContactSim->Slip);
        ManualLog.Pending=0.f;
    }
    // Chaos has advanced the mounts since force evaluation. Sample at the
    // final transform, then undo the extra cosmetic shell lean in all axes.
    const auto& Layout=Body->Layout();
    for (int32 I=0; I<4; ++I)
    {
        const FVector Mount=GetActorTransform().TransformPosition(Layout.Axle(I));
        FHitResult Hit;
        float Travel;
        TourDrive::SampleWheel(Circuit,Mount,Hit,Travel);
        const FVector Hub=Mount+FVector(0,0,Layout.Radius-50.+Travel);
        Body->SetWheelPose(I,I<2?Steer:0.f,Spin[I],Body->GetActorTransform().InverseTransformPosition(Hub));
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (GroundCheck) GroundCheck->Measure(World,TickType,Dt);
#endif
}

void ATourDriver::ExitAutoDrive(const TCHAR* Source)
{
    if (!bAutoDrive || GIsEditor || GetWorld()->WorldType!=EWorldType::Game || IsEngineExitRequested()) return;
    if (Telemetry)
    {
        Telemetry->Close();
        Telemetry.Reset();
    }
    UE_LOG(LogTemp,Display,TEXT("TOUR AI exit via %s, completed laps=%d"),Source,Lap.Count);
    FPlatformMisc::RequestExit(false);
}

void ATourDriver::ReturnToGrid()
{
    if (bStraightTest)
    {
        UE_LOG(LogTemp,Error,TEXT("TOUR STRAIGHT FAIL unexpected reset"));
        FPlatformMisc::RequestExitWithStatus(false,1);
        return;
    }
    if (ManualLog.File)
    {
        ++ManualLog.Resets;
        RecordManual(TEXT("reset"));
    }
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    const bool bMultiReset=IsMultiCarSession() && !bStraight && Route.Length>0.;
    if (bMultiReset)
    {
        const FTransform SlotTx=TourRace::ComputeGridTransform(Route,ActiveGridSlot,Grid.Z);
        SetActorLocationAndRotation(SlotTx.GetLocation(),SlotTx.GetRotation().Rotator(),false,nullptr,ETeleportType::TeleportPhysics);
    }
    else
    {
        SetActorLocationAndRotation(Grid,FRotator::ZeroRotator,false,nullptr,ETeleportType::TeleportPhysics);
    }
    Battery={};
    Powertrain={};
    ApplyPhysicsSettings(false);
    AutoBrakeAidPedal=0.;
    if (ContactSim) ContactSim->Invalidate();
    for (float& S : Spin) S=0.f;
    Steer=0;
    ThrottleInput=BrakeInput=SteeringInput=0;
    LastProgress=StalledSeconds=0;
    bRunning=false;
    if (bMultiReset) Lap.ResetGridSlot(ActiveGridSlot.StationOffsetM*100.,Route.Length);
    else Lap.ResetRun();
    TrackLimits.Reset();
    Chase.Reset();
    Cue={};
    Instruments.ResetRun();
    LastSoundFrame={};
    LastSoundFrame.Profile=bGT3 ? TourSound::EVehicleProfile::GT3_V10 : TourSound::EVehicleProfile::EV_SU7Ultra;
    LastSoundFrame.RedlineRpm=Instruments.DisplayRedline;
    LastSoundFrame.Rpm=Instruments.Rpm;
    LastAudioRivalIndices.Reset();
    LastImpactAudioTime=-10.;
    LastGlobalImpactAudioTime=-10.;
    LastGlobalImpactIntensity=0.f;
    if (DriveSound) DriveSound->ResetDrive();
    if (Body) Body->GetRootComponent()->SetRelativeLocationAndRotation(FVector::ZeroVector,FRotator::ZeroRotator);
    if (!bParticipantCar && IsSpectatorSession())
    {
        for (int32 I=1; I<RaceCars.Num(); ++I)
            if (ATourDriver* Car=RaceCars[I].Get())
                Car->ReturnToGrid();
    }
}

void ATourDriver::CalcCamera(float DeltaTime, FMinimalViewInfo& OutResult)
{
    if (bMenu)
    {
        ApplyMenuCamera();
        Super::CalcCamera(DeltaTime,OutResult);
        OutResult.AspectRatioAxisConstraint=(MenuPage==TourMenu::EPage::Track)
            ? AspectRatio_MaintainYFOV : AspectRatio_MaintainXFOV;
        return;
    }
    // Compose after physics, using the final heading of the focused car. The long boom must not
    // amplify suspension pitch and roll or trail the car by one physics step.
    if (!bPhoto && !bInspect)
    {
        const ATourDriver* Focus=GetFocusedCar();
        const FRotator Heading(0,Focus->GetActorRotation().Yaw,0);
        FVector Mount=Chase.Offset;
        if (Focus->Body && Chase.View==FTourChaseCamera::EView::Hood)
            Mount.Z+=Focus->Body->RearSightlineLift()*FMath::SmoothStep(95.,155.,FMath::Abs(Chase.Aim.Yaw));
        // The GT3 car is shorter and lower than the SU7; pull the boom in to keep similar framing.
        Mount*=Focus->Vehicle().CameraScale;
        Mount.Z+=float(Settings.HeightOffsetCm);
        Camera->SetWorldLocationAndRotation(Focus->GetActorLocation()+Heading.RotateVector(Mount),Heading+Chase.Aim);
        Camera->SetFieldOfView(FMath::Clamp(float(Chase.Fov+Settings.FovOffsetDeg),35.f,110.f));
    }
    Super::CalcCamera(DeltaTime,OutResult);
    if (!bPhoto && !bInspect) OutResult.AspectRatioAxisConstraint=AspectRatio_MaintainYFOV;
}

void ATourDriver::Tick(float Dt)
{
    Super::Tick(Dt);
    if (bParticipantCar)
    {
        TickParticipantCar(Dt);
        return;
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (Replay) { Replay->Tick(Dt); return; }
#endif
    if (bMenu)
    {
        TickMenu(Dt);
        return;
    }
    APlayerController* PC=Cast<APlayerController>(GetController());
    if (!PC || !Body || Dt<=0.f) return;
    const bool Live=IsManualDrive();
    if (!bInputReady && !GIsEditor && (Live || bAutoDrive))
    {
        if (bAutoDrive)
        {
            PC->bShowMouseCursor=true;
            PC->bEnableClickEvents=true;
            // Keep the clickable exit button, but use relative motion during a drag.
            PC->SetInputMode(FInputModeGameAndUI().SetLockMouseToViewportBehavior(EMouseLockMode::LockOnCapture)
                .SetHideCursorDuringCapture(true));
        }
        else
        {
            // Deliver the first press even when it also reacquires viewport focus.
            PC->SetInputMode(FInputModeGameOnly().SetConsumeCaptureMouseDown(false));
        }
        bInputReady=true;
    }
    if (bPendingWindowApply)
    {
        ApplyWindowResCommand();
        bPendingWindowApply=false;
    }
    // In-game Settings screen: F1 on keyboard, Start/Options on gamepad.
    // Esc keeps its existing quit / AI-exit meaning when the menu is closed.
    const bool ToggleSettings=(bEnableSettingsKey||SettingsMenu.bOpen)&&
        (PC->WasInputKeyJustPressed(EKeys::F1)||PC->WasInputKeyJustPressed(EKeys::Gamepad_Special_Right));
    const bool bMenuWasOpen=SettingsMenu.bOpen;
    if (ToggleSettings)
    {
        if (SettingsMenu.bOpen) CloseSettings();
        else OpenSettings();
    }
    if (SettingsMenu.bOpen&&!ToggleSettings) HandleSettingsInput(PC);
    const bool bMenuBlocking=SettingsMenu.bOpen||bMenuWasOpen||ToggleSettings;

    // M returns to the main menu from manual or interactive AI driving.
    if (!bMenuBlocking && !bTest && !bProbe && !bLapTest && !bPhoto && !bStraightTest && !bStraight
        && (Live || IsInteractiveAutoDrive()) && PC->WasInputKeyJustPressed(EKeys::M))
    {
        EnterMenu();
        return;
    }
    if (bAutoDrive && !bMenuBlocking && PC->WasInputKeyJustPressed(EKeys::Escape))
    {
        ExitAutoDrive(TEXT("Esc"));
        return;
    }
    const auto Down=[PC,Live](FKey Key){ return Live && PC->IsInputKeyDown(Key)?1.f:0.f; };
    const auto Axis=[PC,Live](FKey Key){ return Live?PC->GetInputAnalogKeyState(Key):0.f; };
    const auto Press=[PC,Live](FKey Key){ return Live && PC->WasInputKeyJustPressed(Key); };
    const auto Stick=[](float X){ return FMath::Sign(X)*FMath::Max(0.f,(FMath::Abs(X)-.11f)/.89f); };
    if (!bMenuBlocking && (Press(EKeys::R) || Press(EKeys::Gamepad_FaceButton_Top) || (!bAutoDrive && GetActorLocation().Z < -300.)))
        ReturnToGrid();
    if (!bMenuBlocking && (Press(EKeys::I) || Press(EKeys::Gamepad_FaceButton_Right)))
    {
        bInspect=!bInspect;
        Azimuth=0;
        Elevation=14;
        Distance=660;
        Camera->SetFieldOfView(80.f);
    }
    if (!bMenuBlocking && !bInspect && (Live || bAutoDrive) && PC->WasInputKeyJustPressed(EKeys::V)) Chase.CycleView();
    if (!bMenuBlocking && IsSpectatorSession() && RaceCars.Num()>1)
    {
        if (PC->WasInputKeyJustPressed(EKeys::Tab) || PC->WasInputKeyJustPressed(EKeys::RightBracket)
            || PC->WasInputKeyJustPressed(EKeys::Gamepad_RightShoulder))
            CycleFocusCar(1);
        else if (PC->WasInputKeyJustPressed(EKeys::LeftBracket)
            || PC->WasInputKeyJustPressed(EKeys::Gamepad_LeftShoulder))
            CycleFocusCar(-1);
        else
        {
            static const FKey NumKeys[]={EKeys::One,EKeys::Two,EKeys::Three,EKeys::Four,
                EKeys::Five,EKeys::Six,EKeys::Seven,EKeys::Eight,EKeys::Nine};
            for (int32 K=0; K<UE_ARRAY_COUNT(NumKeys) && K<RaceCars.Num(); ++K)
                if (PC->WasInputKeyJustPressed(NumKeys[K])) { SetFocusCar(K); break; }
        }
    }
    if (!bMenuBlocking && Press(EKeys::B)) bShowCue=!bShowCue;
    if (!GIsEditor && !bMenuBlocking && !bMenu && PC->WasInputKeyJustPressed(EKeys::F3))
    {
        using TourSettings::EPerfOverlayMode;
        Settings.PerfOverlay = Settings.PerfOverlay == EPerfOverlayMode::Compact ? EPerfOverlayMode::Detailed
            : Settings.PerfOverlay == EPerfOverlayMode::Detailed ? EPerfOverlayMode::Off
            : EPerfOverlayMode::Compact;
        if (PerfOverlay) PerfOverlay->SetEnabled(Settings.PerfOverlay != EPerfOverlayMode::Off);
    }
    if (PerfOverlay) PerfOverlay->RecordFrameFromEngine(Dt);
    if (!bMenuBlocking && Press(EKeys::Escape)) PC->ConsoleCommand(TEXT("quit"));
    Time+=Dt;
    if (RaceCars.Num()>1) UpdateRaceSession(Dt);
    if (SettingsStatusUntil>0.f && Time>SettingsStatusUntil)
    {
        SettingsStatus.Reset();
        SettingsStatusUntil=0.f;
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (!GIsEditor && FParse::Param(FCommandLine::Get(),TEXT("TourSettingsShot")))
    {
        static int32 ShotStage=-1;
        const int32 Stage=FMath::Clamp(int32((Time-0.8)/1.0),0,7);
        if (Time>=0.8 && ShotStage!=Stage)
        {
            if (Stage<7)
            {
                if (!SettingsMenu.bOpen) OpenSettings();
                SettingsMenu.Category=Stage;
                SettingsMenu.Selection=0;
                static const TCHAR* Names[]={TEXT("physics"),TEXT("driving"),TEXT("camera-display"),TEXT("audio"),
                    TEXT("controls"),TEXT("system"),TEXT("credits")};
                const FString Dir=FPaths::ProjectSavedDir()/TEXT("Settings");
                IFileManager::Get().MakeDirectory(*Dir,true);
                const FString ShotPath=Dir/(FString(TEXT("settings-"))+Names[Stage]+TEXT(".png"));
                FScreenshotRequest::RequestScreenshot(ShotPath,false,false);
                UE_LOG(LogTemp,Display,TEXT("TOUR SETTINGS SHOT %s category=%d"),*ShotPath,Stage);
            }
            ShotStage=Stage;
        }
        if (Time>8.6)
        {
            SettingsMenu.Close();
            FPlatformMisc::RequestExit(false);
            return;
        }
    }
#endif
#if WITH_DEV_AUTOMATION_TESTS
    if (GroundCheck && !GroundCheck->PositionCar(Dt)) return;
#endif
    const bool bReference=bPhoto && FParse::Param(FCommandLine::Get(),TEXT("TourReference"));
    const bool bKerbGrassPhotos=bPhoto && FParse::Param(FCommandLine::Get(),TEXT("TourKerbGrass"));
    const bool bCircuitPhotos=bPhoto && FParse::Param(FCommandLine::Get(),TEXT("TourSilverstone"));
    if (bKerbGrassPhotos)
    {
        struct FKerbView
        {
            const TCHAR* Name;
            double StationM;
            double CarLatFromEdgeCm; // signed: <0 left, >0 right; offset from track edge toward/onto kerb
            int32 EdgeSide;          // -1 left edge, +1 right edge, 0 centerline
            double CamAheadCm, CamLatCm, CamHeightCm;
            double LookAheadCm, LookLatCm, LookHeightCm;
            float Fov;
            bool bHideCar;
        };
        static constexpr FKerbView Views[]={
            // 1. Low-angle grazing close-up on Club inner apex kerb + grass verge behind it
            {TEXT("01-kerb-club-closeup"),    5565., -95., +1, -460.,  +52.,  38., +450.,  +56.,   8., 42.f, false},
            // 2. Low-angle close-up on Becketts inner kerb, anti-cut strip & trackside grass edge
            {TEXT("02-kerb-becketts-closeup"),3742., +110.,-1, -460.,  -65.,  44., +420.,  -90.,   8., 44.f, false},
            // 3. Driving chase view at Becketts with left wheels riding the kerb & grass verges in frame
            {TEXT("03-chase-becketts-kerb"),  3735.,  +35.,-1, -760.,  +65., 180., +900.,  -40.,  55., 62.f, false},
            // 4. Close-medium trackside grass & verge framing at Club infield + kerb border
            {TEXT("04-grass-verge-club"),     5545., -260.,+1, -780., +260., 165., +950., +560.,  10., 56.f, false},
            // 5. Elevated Club-Becketts corner overview showing kerbs + whole-corner grass/verge
            {TEXT("05-overview-becketts"),    3720.,   0.,  0, -3950., -750., 1850., +600., +150.,  0., 68.f, false},
        };
        static double LastWallS=0.;
        static double WallAccumS=0.;
        static int32 WallFrames=0;
        const double NowWallS=FPlatformTime::Seconds();
        if (LastWallS>0. && PhotoStage>0)
        {
            const double DeltaWall=NowWallS-LastWallS;
            if (DeltaWall>0. && DeltaWall<0.5)
            {
                WallAccumS+=DeltaWall;
                ++WallFrames;
            }
        }
        LastWallS=NowWallS;

        const int32 Stage=int32(Time/1.6);
        if (Stage>=UE_ARRAY_COUNT(Views))
        {
            const double AvgMs=WallFrames>0 ? (WallAccumS/WallFrames)*1000. : 0.;
            const double AvgFps=AvgMs>0. ? 1000./AvgMs : 0.;
            UE_LOG(LogTemp,Display,TEXT("TOUR KERBGRASS PERF frames=%d avg_ms=%.2f avg_fps=%.1f"),
                   WallFrames,AvgMs,AvgFps);
            FPlatformMisc::RequestExit(false);
            return;
        }
        const FKerbView& V=Views[Stage];
        const double D=V.StationM*100.;
        const FVector2D Center2D=Route.At(D);
        const FVector2D Fwd2D=(Route.At(D+200.)-Route.At(D-200.)).GetSafeNormal();
        const FVector2D Right2D(-Fwd2D.Y,Fwd2D.X);
        const TourDrive::FProjection Proj=Route.Project(Center2D);
        const double HalfW=TourCircuit::FLayout::Width(Proj.Edge);
        const double AnchorLat=V.EdgeSide==0 ? 0. : V.EdgeSide*HalfW;
        const FVector Anchor(Center2D+Right2D*AnchorLat,0.);
        const FVector Fwd3(Fwd2D.X,Fwd2D.Y,0.);
        const FVector Right3(Right2D.X,Right2D.Y,0.);
        const FRotator Facing=Fwd3.Rotation();
        bInspect=true;
        if (PhotoStage==Stage*2)
        {
            const FVector CarPos=Anchor+Right3*V.CarLatFromEdgeCm+FVector(0,0,51.);
            SetActorLocationAndRotation(CarPos,Facing,false,nullptr,ETeleportType::TeleportPhysics);
            Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
            Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
            ++PhotoStage;
        }
        const FVector CamPos=Anchor+Fwd3*V.CamAheadCm+Right3*V.CamLatCm+FVector(0,0,V.CamHeightCm);
        const FVector LookAt=Anchor+Fwd3*V.LookAheadCm+Right3*V.LookLatCm+FVector(0,0,V.LookHeightCm);
        Camera->SetWorldLocationAndRotation(CamPos,(LookAt-CamPos).Rotation());
        Camera->SetFieldOfView(V.Fov);
        if (Time>1.6*Stage+1.35 && PhotoStage==Stage*2+1)
        {
            ++PhotoStage;
            FString OutDir=FPaths::ProjectSavedDir()/TEXT("KerbGrassShots");
            FParse::Value(FCommandLine::Get(),TEXT("TourOutput="),OutDir,false);
            IFileManager::Get().MakeDirectory(*OutDir,true);
            const FString ShotPath=OutDir/(FString(V.Name)+TEXT(".png"));
            FScreenshotRequest::RequestScreenshot(ShotPath,false,false);
            UE_LOG(LogTemp,Display,TEXT("TOUR KERBGRASS SHOT %s"),*ShotPath);
        }
    }
    else if (bCircuitPhotos)
    {
        struct FView { double Station,Yaw,Pitch,Range,Fov; };
        static constexpr FView Views[]={
            {-33.,-7.,10.,1680.,70.}, {3720.,-11.,26.,6200.,72.},
            {4860.,15.,21.,4500.,72.}, {5460.,12.,18.,3400.,73.},
            {0.,0.,78.,155000.,79.}
        };
        const int32 Stage=int32(Time/2.);
        if (Stage>=UE_ARRAY_COUNT(Views)) { FPlatformMisc::RequestExit(false); return; }
        const FView& View=Views[Stage];
        const double D=View.Station*100.;
        const FVector Focus(Route.At(D),51.);
        const FRotator Facing=FVector(Route.At(D+200.)-Route.At(D-200.),0).Rotation();
        bInspect=true;
        if (PhotoStage==Stage*2)
        {
            SetActorLocationAndRotation(Focus,Facing,false,nullptr,ETeleportType::TeleportPhysics);
            ++PhotoStage;
        }
        const bool bOverview=Stage==UE_ARRAY_COUNT(Views)-1;
        const FRotator Look(-View.Pitch,bOverview ? 90. : Facing.Yaw+View.Yaw,0);
        const FVector Target=bOverview ? FVector(Route.Bounds.GetCenter(),0.) : Focus;
        Camera->SetWorldLocationAndRotation(Target-Look.Vector()*View.Range,Look);
        Camera->SetFieldOfView(View.Fov);
        if (Time>2.*Stage+1.8 && PhotoStage==Stage*2+1)
        {
            ++PhotoStage;
            PC->ConsoleCommand(TEXT("Shot"));
        }
    }
    else if (bPhoto)
    {
        if (Time>2 && PhotoStage==0) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>3 && PhotoStage==1) { ++PhotoStage; bInspect=true; Azimuth=132; Elevation=11; Distance=530; }
        if (Time>4 && PhotoStage==2) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>5 && PhotoStage==3)
        {
            ++PhotoStage;
            Azimuth=40;
            Distance=580;
            Elevation=9;
        }
        if (Time>6 && PhotoStage==4) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>7 && PhotoStage==5)
        {
            ++PhotoStage;
            const double Station=380000.;
            const auto Spot=Route.At(Station);
            const auto Direction=(Route.At(Station+300.)-Spot).GetSafeNormal();
            const bool bProfiles=FParse::Param(FCommandLine::Get(),TEXT("TourSide"));
            const FRotator Heading=FVector(Direction,0).Rotation();
            // Turn the car on the mark so both profiles get the same sunlight,
            // framing and background. Keep the usual overview facing forward.
            SetActorLocationAndRotation(FVector(Spot,51.),bProfiles ? Heading+FRotator(0,180,0) : Heading,
                false,nullptr,ETeleportType::TeleportPhysics);
            if (bProfiles)
            {
                Azimuth=90;
                // Reconstruct the side views from projected hub spacing and
                // overhang. The showroom shot uses a wider lens than the left.
                Camera->SetFieldOfView(bReference ? 25.3f : 37.f);
                Distance=bReference ? 1150 : 980;
                Elevation=bReference ? .3f : 3.f;
            }
            else
            {
                Azimuth=10;
                Distance=1900;
                Elevation=21;
            }
        }
        if (Time>8 && PhotoStage==6) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>9 && PhotoStage==7)
        {
            if (!FParse::Param(FCommandLine::Get(),TEXT("TourSide")))
            {
                FPlatformMisc::RequestExit(false);
                return;
            }
            ++PhotoStage;
            SetActorRotation(GetActorRotation()+FRotator(0,180,0),ETeleportType::TeleportPhysics);
            Azimuth=-90;
            if (bReference)
            {
                Camera->SetFieldOfView(57.8f);
                Distance=560;
                Elevation=.4f;
            }
        }
        if (Time>10 && PhotoStage==8) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>11 && PhotoStage==9)
        {
            if (!FParse::Param(FCommandLine::Get(),TEXT("TourDetails")))
            {
                FPlatformMisc::RequestExit(false);
                return;
            }
            ++PhotoStage;
            Azimuth=0;
            Camera->SetFieldOfView(bReference ? 19.6f : 37.f);
            Elevation=bReference ? 1.1f : 3.f;
            Distance=bReference ? 1040 : 810;
        }
        if (Time>12 && PhotoStage==10) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>13 && PhotoStage==11)
        {
            ++PhotoStage;
            // Inspect dry road roughness almost parallel to the grid.
            Elevation=3;
            const FVector2D Mark=Route.At(7600.);
            SetActorLocationAndRotation(FVector(Mark,51.),FRotator::ZeroRotator,
                false,nullptr,ETeleportType::TeleportPhysics);
            Azimuth=-22;
            Distance=860;
            Camera->SetFieldOfView(49.f);
        }
        if (Time>14 && PhotoStage==12) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>15 && PhotoStage==13)
        {
            ++PhotoStage;
            Azimuth=180;
            Elevation=4;
            Distance=825;
            Camera->SetFieldOfView(34.f);
        }
        if (Time>16 && PhotoStage==14) { ++PhotoStage; PC->ConsoleCommand(TEXT("Shot")); }
        if (Time>17) FPlatformMisc::RequestExit(false);
    }
    const FTransform T=GetActorTransform();
    const FVector Position=T.GetLocation(), Forward=GetActorForwardVector();
    const FVector Velocity=Chassis->GetPhysicsLinearVelocity()*.01;
    const TourDrive::FProjection Road=bStraight ?
        TourDrive::FProjection{Position.X,FMath::Abs(Position.Y-Grid.Y),{1.,0.},{Position.X,Grid.Y},0} :
        Route.Project(FVector2D(Position));
    bWrongWay=(FVector2D(Velocity)|Road.Tangent)<-3.;
    Speed=Velocity.Size2D()*3.6;
    // Physics-derived speed-dependent road-wheel steering envelope (degrees):
    // Ackermann kinematics + slick peak slip angle reserve so low speed keeps
    // full lock (~26 deg GT3 / ~31 deg SU7) and high speed retains cornering
    // authority (~8.9 deg @ 250 km/h instead of collapsed 0.97 deg).
    // Legacy compat and open-loop Probe keep historical 33/(1+0.00053*kph^2).
    const double MaxLockDeg=bGT3 ? 26.0 : 31.0;
    const double PeakAlphaDeg=FMath::RadiansToDegrees(TireState.Params.PeakSlipAngle);
    const double EstMaxLatMps2=(bGT3 ? 2.05 : 1.55)*9.81;
    const float Limit=(bUltra && !bPhysicsCompat && !bProbe)
        ? float(TourSteering::PhysicalSteerLimitDeg(Velocity.Size2D(),
            bGT3 ? TireState.Profile.WheelbaseM : 3.0, MaxLockDeg, PeakAlphaDeg, EstMaxLatMps2))
        : FMath::Clamp(33.0/(1.f+.00053f*Speed*Speed),bUltra ? .35 : 3.,33.0);
    // Read the unprocessed steering axis so the local dead zone is applied once.
    const bool ManualUltra=Live && bUltra && !bStraight
#if WITH_DEV_AUTOMATION_TESTS
        && !GroundCheck
#endif
        ;
    const float Wheel=ManualUltra && PC->PlayerInput ? PC->PlayerInput->GetRawKeyValue(EKeys::Gamepad_LeftX)
        : Axis(EKeys::Gamepad_LeftX);
    TourSteering::FInputFilter SteeringFilter;
    SteeringFilter.Deadzone=Settings.SteeringDeadzone;
    SteeringFilter.CurveExponent=Settings.SteeringCurve;
    SteeringFilter.LinearScale=Settings.SteeringSensitivity;
    SteeringFilter.QuadraticMix=.48;
    TourDrive::FManualInput Controls;
    if (!bMenuBlocking)
        Controls={Down(EKeys::D)-Down(EKeys::A),Wheel,
            FMath::Max(Down(EKeys::W),Axis(EKeys::Gamepad_RightTriggerAxis)),
            FMath::Max(Down(EKeys::S),Axis(EKeys::Gamepad_LeftTriggerAxis))};
    if (bBrakeAssistAid&&!bMenuBlocking&&Live&&bUltra&&!bStraight)
    {
        // Optional corner-entry aid: automatically applies brake when the
        // planner cue asks for braking and releases once below target speed.
        const double V=Velocity.Size2D();
        const double TargetMps=Cue.TargetKph/3.6;
        const double Want=(Cue.bBrake&&Cue.TargetKph>0.&&V>TargetMps+.5)?1.:0.;
        AutoBrakeAidPedal=TourBrakeModes::KeyboardBrakeStep(AutoBrakeAidPedal,Want,Dt,6.,10.);
        Controls.Brake=FMath::Max(Controls.Brake,float(AutoBrakeAidPedal));
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (ManualReplay)
    {
        const int32 Test=ManualReplay->Test;
        Controls={};
        ManualReplay->Read(*this,Road,Time,Limit,Controls);
        if (Test!=ManualReplay->Test) return;
    }
#endif
    float Pedal=bTest ? (Time<2.5f ? .60f : 0.f) : Controls.Throttle;
    float Brake=bTest ? (Time>2.5f ? 1.f : 0.f) : Controls.Brake;
    float Input=bTest ? .055f : Controls.Demand(SteeringFilter);
    ManualLimit=Limit;
    if (bStraightTest)
    {
        // Open-loop normalized controls only. Settle, launch, coast, full brake.
        const double Seconds=Time-Dt+1.e-6;
        Pedal=Seconds>=2. && Seconds<62. ? 1.f : 0.f;
        Brake=Seconds>=72. ? 1.f : 0.f;
        Input=0.f;
    }
    if (bProbe || bLapTest)
    {
        MinDt=FMath::Min(MinDt,double(Dt));
        MaxDt=FMath::Max(MaxDt,double(Dt));
        ++Ticks;
    }
    if (bProbe)
    {
        // Open-loop lane change on the grid straight. Commands are applied at
        // the start of each time interval, before this tick's physics step.
        const double Seconds=Time-Dt+1.e-6;
        Pedal=Seconds<4. ? 1.f : 0.f;
        Input=Seconds<4. ? 0.f : Seconds<4.5 ? .28f : Seconds<5. ? -.28f : 0.f;
        Brake=Seconds<6. ? 0.f : .90f;
        if (Brake>0 && BrakeStation<0) BrakeStation=Position.X;
        PeakSpeed=FMath::Max(PeakSpeed,Speed);
        PeakYaw=FMath::Max(PeakYaw,FMath::Abs(Chassis->GetPhysicsAngularVelocityInDegrees().Z));
    }
    if (bMenuBlocking && Live)
    {
        // Hold the manual car stationary while settings are being edited.
        Pedal=0.f;
        Brake=1.f;
        Input=0.f;
    }
    const auto& Layout=Body->Layout();
    // Aim from the rear axle at a point ahead on the road. Both drivers
    // feed normalized controls through the same filter and tires as a gamepad.
    if (Racer)
    {
        if (bUltra && !bGT3)
        {
            Racer->Car.AvailableDCWatts=Battery.AvailableW(Dt);
            Racer->SetPowerBudget(Battery.AvailableW(1.0));
        }
        Racer->Drive(Dt,Road.Edge,FVector2D(Position),FVector2D(Forward),FVector2D(Velocity),
            Chassis->GetPhysicsAngularVelocityInRadians().Z,PreviousSlip,Layout.Rear,Layout.Base(),
            Limit,Input,Pedal,Brake,TargetSpeed);
    }
    else if (bLapTest || bAutoDrive)
    {
        const double LookAhead=bAutoDrive ? FMath::Clamp(Speed*15.,1050.,2350.) : 1150.;
        const FVector2D Rear=FVector2D(Position-Forward*Layout.Rear);
        const FVector2D Delta=Route.At(Road.Along+LookAhead)-Rear;
        const double Lateral=Delta|FVector2D(GetActorRightVector());
        const double Requested=FMath::RadiansToDegrees(FMath::Atan2(2.*Layout.Base()*Lateral, Delta.SizeSquared()));
        Input=FMath::Clamp(Requested/Limit,-1.,1.);
        if (bAutoDrive)
        {
            TargetSpeed=FMath::Min(double(SpeedCap),TargetKph(Road.Along,Route.Length));
            const double Error=TargetSpeed-Speed;
            Pedal=FMath::Clamp(.10+Error*.08,0.,1.);
            Brake=FMath::Clamp((-Error-1.5)*.08,0.,.70);
        }
        else
        {
            TargetSpeed=FMath::Min(95.,TargetKph(Road.Along,Route.Length));
            Pedal=FMath::Clamp(.08+(TargetSpeed-Speed)*.06,0.,.72);
            Brake=FMath::Clamp((Speed-TargetSpeed-1.)*.05,0.,.5);
        }
    }
    if (bAutoDrive)
    {
        PeakThrottle=FMath::Max(PeakThrottle,Pedal);
        PeakBrake=FMath::Max(PeakBrake,Brake);
        PeakSpeed=FMath::Max(PeakSpeed,Speed);
    }
    if (bLapTest || bAutoDrive) MaxDeviation=FMath::Max(MaxDeviation,Road.Distance);
#if WITH_DEV_AUTOMATION_TESTS
    if (GroundCheck) GroundCheck->Drive(Input,Pedal,Brake);
#endif
    if (ManualUltra)
    {
        // Filter normalized [-1, +1] steering command through ManualSteer
        // (rates 5.25/18/22/16 s^-1 are normalized, not degrees/s), then scale
        // by the physical speed-dependent road-wheel limit. Apply physics-derived
        // high-speed manual taper (full unlock on countersteer).
        const double YawRateRadS=Chassis->GetPhysicsAngularVelocityInRadians().Z;
        const double SideslipRad=FMath::Atan2(Velocity|GetActorRightVector(),
            FMath::Max(1.,FMath::Abs(Velocity|Forward.GetSafeNormal2D())));
        const float ScaledInput=float(TourSteering::SpeedScaledDemand(Input,Velocity.Size2D(),YawRateRadS,SideslipRad));
        const float CurrentNorm=FMath::Clamp(Steer/FMath::Max(.1f,Limit),-1.f,1.f);
        const float NextNorm=TourDrive::ManualSteer(CurrentNorm,ScaledInput,Dt,Controls.Keys!=0.f,SteeringFilter);
        Steer=NextNorm*Limit;
    }
    else Steer=FMath::FInterpTo(Steer,Input*Limit,Dt,7.f);
    ThrottleInput=Pedal;
    BrakeInput=Brake;
    // The front tires use the filtered angle, which can lag a reversal.
    SteeringInput=bAutoDrive ? FMath::Clamp(Steer/Limit,-1.f,1.f) : Input;
    bRunning |= Pedal>.05f || Speed>1.;
    bool OnRoad=true;
    if (!bStraight)
    {
        double WheelExcessCm[4]={0.,0.,0.,0.};
        const FVector2D Pos2D(Position.X,Position.Y);
        const FVector2D Fwd2D=FVector2D(Forward.X,Forward.Y).GetSafeNormal();
        const FVector2D Right2D(-Fwd2D.Y,Fwd2D.X);
        const double LongOff[4]={Layout.Front,Layout.Front,-Layout.Rear,-Layout.Rear};
        const double LatOff[4]={-Layout.HalfTrack,Layout.HalfTrack,-Layout.HalfTrack,Layout.HalfTrack};
        for (int32 I=0; I<4; ++I)
        {
            const FVector2D WheelPos=Pos2D+Fwd2D*LongOff[I]+Right2D*LatOff[I];
            const auto WP=Route.Project(WheelPos,Road.Edge);
            const double HalfW=TourCircuit::FLayout::Width(WP.Edge);
            const double SignedAcross=FVector2D::CrossProduct(WP.Tangent,WheelPos-WP.Point);
            const double KerbProbe=SignedAcross>=0. ? (HalfW+51.5) : -(HalfW+51.5);
            const bool bHasKerb=FTourChaseCamera::KerbAt(WP.Along,KerbProbe,HalfW)>.05;
            const double LegalEdge=HalfW+(bHasKerb ? TourDrive::FTrackLimits::KerbWidthCm : 0.)
                +TourDrive::FTrackLimits::TireTreadHalfCm;
            WheelExcessCm[I]=WP.Distance-LegalEdge;
        }
        if (bRunning) OnRoad=TrackLimits.Update(Dt,WheelExcessCm);
        else TrackLimits.Reset();
    }
    const int32 PreviousCount=Lap.Count;
    const double PreviousLapProgress=Lap.Progress;
    if (bRunning && !bStraight)
    {
        Lap.Advance(Dt,Road.Along,Route.Length,OnRoad);
        // Reset off-track debounce cleanly on crossing Start/Finish onto a fresh lap.
        if (Lap.Count!=PreviousCount || Lap.Progress+Route.Length*.5<PreviousLapProgress)
            TrackLimits.Reset();
    }
    if (bAutoDrive)
    {
        Leftmost=FMath::Min(Leftmost,SteeringInput);
        Rightmost=FMath::Max(Rightmost,SteeringInput);
        // Use signed lap progress so rocking back and forth cannot mask a stall.
        if (Lap.Count!=PreviousCount || Lap.Progress>=LastProgress+200.)
        {
            LastProgress=Lap.Progress;
            StalledSeconds=0;
        }
        else StalledSeconds+=Dt;
        if (!Lap.bValid || Position.Z < -300. || StalledSeconds>5.)
        {
            if (!bRecovering)
                UE_LOG(LogTemp,Warning,TEXT("TOUR AI recovery station=%.1f m error=%.2f m stalled=%.2f s"),
                    Road.Along*.01,Road.Distance*.01,StalledSeconds);
            bRecovering=true;
            Lap.bValid=false;
        }
        else bRecovering=false;
    }

    // Springs supply vertical load. Tire forces act at the contact patch so
    // braking and cornering transfer weight through the rigid body.
    int32 Contacts=0;
    double MaxSlip=0;
    double Kerb=0.;
    TourSound::FFrame Sound;
    Body->SetBrakeIntensity(BrakeInput);
    double TotalSpinRate=0.;
    TourUltra::FContact Patches[4];
    FVector Points[4], Longs[4], Lats[4];
    TourDrive::FWheelStep Steps[4];
    double GripBudget[4]={}, BeyondEdge[4]={}, WheelKerb[4]={};
    const double BodyKg=bUltra ? TireState.Profile.MassKg : Mass;
    // Only sweep mounts near a surface transition or during rapid vertical motion.
    const bool NearEdge=!bStraight && Road.Distance+200.+100.*Velocity.Size2D()*Dt>=600.;
    // In the transition envelope Chaos owns all four contacts, aero and
    // battery. Presentation consumes the last completed physics snapshot.
    // Circuit Ultra always runs on the Chaos substep solver so centerline and
    // edge/kerb contact use the same suspension and tire integration.
    const float Wetness=float((TireState.bBrakePackage&&TireState.BrakeControllerConfig.bWetMode)?1.:0.);
    int32 ManualShift=0;
    if (bGT3 && Live && !bMenuBlocking && !bAutoDrive)
    {
        if (Press(EKeys::LeftShift) || Press(EKeys::Gamepad_RightShoulder)) ManualShift=1;
        else if (Press(EKeys::LeftControl) || Press(EKeys::Gamepad_LeftShoulder)) ManualShift=-1;
    }
    if (ManualShift!=0 && !ContactSim) TireState.PendingShiftRequest=ManualShift;
    const bool Scheduled=ContactSim && ContactSim->Begin(true,Road.Edge,{Pedal,Brake,Steer,GripScale,Wetness,ManualShift});
    if (Scheduled)
    {
        Contacts=ContactSim->Contacts;
        MaxSlip=ContactSim->Slip;
        Kerb=ContactSim->Kerb;
        for (int32 I=0; I<4; ++I)
        {
            Patches[I]=ContactSim->Patches[I];
            BeyondEdge[I]=ContactSim->Beyond[I];
            WheelKerb[I]=ContactSim->Amount[I];
        }
    }
    else
    {
        for (int32 I=0; I<4; ++I)
        {
            const bool Front=I<2;
            const FVector Hub=T.TransformPosition(Layout.Axle(I));
            const FVector At=Chassis->GetPhysicsLinearVelocityAtPoint(FVector(Hub.X,Hub.Y,0.))*.01;
            const double Static=BodyKg*9.81*(Front?Layout.Rear:Layout.Front)/(2.*Layout.Base());
            if (Front && bUltra && TireState.bSteeringActive)
            {
                TourSteering::FSteerGeometry SG;
                SG.WheelbaseM=.01*Layout.Base();
                SG.TrackM=.02*Layout.HalfTrack;
                SG.AckermannFactor=1.;
                const auto Pair=TourSteering::Ackermann(FMath::DegreesToRadians(double(Steer)),SG);
                const bool bRight=Steer>=0.f;
                const double Angle=FMath::Abs(Steer)<1.e-5 ? 0. :
                    (I==0 ? (bRight?Pair.OuterRad:Pair.InnerRad) : (bRight?Pair.InnerRad:Pair.OuterRad));
                Longs[I]=Forward.RotateAngleAxis(FMath::RadiansToDegrees(Angle),FVector::UpVector).GetSafeNormal2D();
            }
            else
                Longs[I]=Forward.RotateAngleAxis(Front?Steer:0.f,FVector::UpVector).GetSafeNormal2D();
            Lats[I]=FVector::CrossProduct(FVector::UpVector,Longs[I]);
            const double SpeedX=At.Dot(Longs[I]);
            const double Slip=TourVehicle::SlipAngle(At.Dot(Lats[I]),SpeedX);
            const bool FastVertical=FMath::Abs(At.Z)*100.*Dt>1.5;
            const FVector Delta=(NearEdge || FastVertical) ? Chassis->GetPhysicsLinearVelocityAtPoint(Hub)*Dt : FVector::ZeroVector;
            auto& Step=Steps[I];
            Step.Integrate(Circuit,Hub,Delta,Static,At.Z,[&](FVector Point,float Offset,double Load)
            {
    #if WITH_DEV_AUTOMATION_TESTS
                if (GroundCheck) GroundCheck->Support(I,Point,Offset);
    #endif
                const auto Patch=NearEdge ? Route.Project(FVector2D(Point), Road.Edge) : Road;
                const double Beyond=NearEdge ? Patch.Distance-TourCircuit::FLayout::Width(Patch.Edge) : 0.;
                const bool Asphalt=Beyond<=0.;
                BeyondEdge[I]+=Load*Beyond;
                if (!Asphalt && Load>0.)
                {
                    const double Across=FVector2D::CrossProduct(Patch.Tangent,FVector2D(Point)-Patch.Point);
                    const double Amount=FTourChaseCamera::KerbAt(Patch.Along,Across,TourCircuit::FLayout::Width(Patch.Edge));
                    WheelKerb[I]+=Load*Amount;
                    Kerb=FMath::Max(Kerb,Amount);
                }
                // At constant slip angle the lateral demand is linear in grip.
                // Average each sample's nonlinear load capacity before motor allocation.
                if (bUltra)
                {
                    GripBudget[I]+=TourTire::GripAtLoad(Load,
                        Asphalt?TourTire::ESurface::DryAsphalt:TourTire::ESurface::Grass,0.,TireState.Params);
                    return FVector2D::ZeroVector;
                }
                GripBudget[I]+=Load*(Asphalt?1.34:.61);
                const double Power=Front ? 0. : Pedal*FMath::Min(4400.,175000./FMath::Max(1.,FMath::Abs(SpeedX)));
                const double Retard=(Brake*(Front?5500.:4100.)+60.)*FMath::Clamp(SpeedX*1.7,-1.,1.);
                return TourDrive::ContactForce(Load,Power-Retard,Slip,Asphalt);
            },BodyKg/Mass,bUltra);
    #if WITH_DEV_AUTOMATION_TESTS
            if (GroundCheck) GroundCheck->StepResult(I,Step.Count,Step.Fraction,Step.Force.Z);
    #endif
            if (Step.Fraction<=0.)
            {
                Instruments.Tires[I].Update(Dt,0.,0.,0.);
                continue;
            }
            ++Contacts;
            MaxSlip=FMath::Max(MaxSlip,FMath::Abs(Slip));
            Points[I]=FVector(Hub.X,Hub.Y,Step.Height);
            const double Weight=FMath::Max(1.,Step.Force.Z*Step.Count);
            BeyondEdge[I]/=Weight;
            WheelKerb[I]/=Weight;
            GripBudget[I]/=Step.Count;
            const double BaseLoad=Step.Fraction>0. ? Step.Force.Z/Step.Fraction : 0.;
            Patches[I]={BaseLoad,SpeedX,Slip,BeyondEdge[I]<=0.,GripScale,GripBudget[I]};
            Patches[I].TravelM=Step.TravelM;
            Patches[I].VcompMps=Step.VcompMps;
            Patches[I].SpringN=Step.SpringN;
            Patches[I].DamperN=Step.DamperN;
            Patches[I].BumpStopN=Step.BumpStopN;
            Patches[I].SurfaceKind=(bUltra&&TireState.bSurfaceActive) ?
                (Patches[I].Asphalt ? 0 : (WheelKerb[I]>.25 ? 2 : 3)) : -1;
            Patches[I].Wetness=Wetness;
        }
        if (bUltra)
        {
            double Tr[4]={}, Ld[4]={}, Arb[4]={};
            for (int32 I=0; I<4; ++I)
            {
                Tr[I]=Steps[I].Fraction>0. ? Steps[I].TravelM : -TourVehicle::TravelLimit;
                Ld[I]=Steps[I].Fraction>0. ? Patches[I].LoadN : 0.;
            }
            TourVehicle::AntiRoll(BodyKg/Mass,Tr,Ld,Arb);
            for (int32 I=0; I<4; ++I)
            {
                if (Steps[I].Fraction<=0.) continue;
                Patches[I].LoadN=Ld[I];
                Patches[I].ArbN=Arb[I];
                GripBudget[I]=TourTire::GripAtLoad(Ld[I],
                    Patches[I].Asphalt?TourTire::ESurface::DryAsphalt:TourTire::ESurface::Grass,0.,TireState.Params);
                Patches[I].MeanGripN=GripBudget[I];
            }
        }
        if (bUltra)
        {
            if (TireState.bAeroGT)
            {
                const FVector Up=GetActorUpVector(),Right=GetActorRightVector(),Fwd2=Forward.GetSafeNormal2D();
                TireState.AeroRideHeightFrontM=FMath::Clamp(.10-.5*(Patches[0].TravelM+Patches[1].TravelM),.015,.45);
                TireState.AeroRideHeightRearM=FMath::Clamp(.10-.5*(Patches[2].TravelM+Patches[3].TravelM),.015,.45);
                TireState.AeroPitchRad=FMath::Asin(FMath::Clamp(Forward.Z,-.35,.35));
                TireState.AeroRollRad=FMath::Atan2(-Right.Z,FMath::Max(.1,Up.Z));
                TireState.AeroYawRad=FMath::Atan2(Velocity|Right,FMath::Max(1.,FMath::Abs(Velocity|Fwd2)));
            }
            TireState.AssistYawRateRad=Chassis->GetPhysicsAngularVelocityInRadians().Z;
            TireState.AssistSteerRad=FMath::DegreesToRadians(double(Steer));
            TireState.AssistSideslipRad=FMath::Atan2(Velocity|GetActorRightVector(),
                FMath::Max(1.,FMath::Abs(Velocity|Forward.GetSafeNormal2D())));
            Powertrain=TourUltra::Step(Patches,Velocity.Size2D(),Pedal,Brake,Battery,&TireState,Dt);
        }
        if (ContactSim)
        {
            ContactSim->Contacts=Contacts;
            ContactSim->Slip=MaxSlip;
            ContactSim->Kerb=Kerb;
            for (int32 I=0; I<4; ++I)
            {
                ContactSim->Patches[I]=Patches[I];
                ContactSim->Beyond[I]=BeyondEdge[I];
                ContactSim->Amount[I]=WheelKerb[I];
            }
        }
    }
    for (int32 I=0; I<4; ++I)
    {
        if (!Scheduled && Steps[I].Fraction<=0.) continue;
        const auto& Patch=Patches[I];
        const double Static=BodyKg*9.81*(I<2?Layout.Rear:Layout.Front)/(2.*Layout.Base());
        const auto& Tire=Powertrain.Wheel[I];
        const FVector2D Force=bUltra ? FVector2D(Tire.LongitudinalN(),Tire.LateralN) : FVector2D(Steps[I].Force);
        const double GripN=bUltra ? Tire.GripN : GripBudget[I];
            const double SpinRate=(bUltra ? Tire.TreadMps/TireState.Profile.WheelRadiusM : Patch.SpeedMps*100./Layout.Radius)*Steps[I].Fraction;
        Sound.Road.AddWheel(Patch.LoadN/Static,Patch.SlipAngleRad,Brake,
            BeyondEdge[I],WheelKerb[I],bUltra ? FMath::Abs(Powertrain.Wheel[I].SlipRatio) : -1.);
        Instruments.Tires[I].Update(Dt,Patch.LoadN/Static,Force.Size()/FMath::Max(1.,GripN),Patch.SlipAngleRad);
        if (Scheduled) continue;
        Chassis->AddForceAtLocation((Longs[I]*Force.X+Lats[I]*Force.Y+FVector::UpVector*Patch.LoadN)*100.,Points[I]);
        TotalSpinRate+=FMath::Abs(SpinRate);
        Spin[I]=FMath::Fmod(Spin[I]+FMath::RadiansToDegrees(SpinRate*Dt),360.);
        if (Spin[I]<0.f) Spin[I]+=360.f;
    }
    if (Live && !bStraight)
    {
        if (bUltra)
        {
            double Capacity=0.;
            for (const auto& Tire : Powertrain.Wheel) Capacity+=Tire.GripN;
            TourBrakePlanner::FBrakeEnvelope CueEnv=TourBrakePlanner::FBrakeEnvelope::GT3Race();
            CueEnv.MassKg=BodyKg;
            CueEnv.LoadRefN=TireState.Compound.LoadRefN;
            CueEnv.RearLoadRefN=TireState.RearLoadRefN;
            CueEnv.LoadSlope=TireState.Compound.LoadSlope;
            CueEnv.WheelRadiusM=TireState.Profile.WheelRadiusM;
            CueEnv.WheelbaseM=TireState.Profile.WheelbaseM;
            CueEnv.StaticFrontShare=TireState.Profile.StaticFrontShare;
            CueEnv.BaseClA=bGT3 ? TireState.Profile.BaseClA : TourUltra::FSpec::DownArea;
            CueEnv.BrakeDeltaClA=bGT3 ? 0. : TireState.AeroBrakeSpec.BrakeDeltaClA;
            CueEnv.BaseCdA=bGT3 ? TireState.Profile.BaseCdA : TourUltra::FSpec::CdA;
            CueEnv.BrakeDeltaCdA=bGT3 ? 0. : TireState.AeroBrakeSpec.BrakeDeltaCdA;
            CueEnv.BrakeTorqueFrontNm=TourBrakeHardware::FullPedalTorqueNm(TireState.BrakeControllerConfig.Hardware,true);
            CueEnv.BrakeTorqueRearNm=TourBrakeHardware::FullPedalTorqueNm(TireState.BrakeControllerConfig.Hardware,false);
            const double WetFactor=TireState.BrakeControllerConfig.bWetMode ? .78 : 1.;
            const double Grip=FMath::Min(Capacity/BodyKg,TireState.Compound.DryMu*9.81*GripScale*WetFactor);
            Cue.Update(Road.Along,Route.Length,FVector2D::CrossProduct(Road.Tangent,FVector2D(Position)-Road.Point)*.01,
                Velocity.Size2D(),Grip,Powertrain.DriveN/BodyKg,&CueEnv,TourDrive::FBrakeCueConfig{},
                SharedHighBrakePlan.IsValid() ? &SharedHighBrakePlan : nullptr);
        }
        // Sample commands and location before physics. For a solver-owned
        // step wait for its actual tire forces before writing this same row.
        if (Scheduled && ManualLog.File)
        {
            ManualLog.At=T;
            ManualLog.YawRate=Chassis->GetPhysicsAngularVelocityInDegrees().Z;
            ManualLog.Pending=Dt;
        }
        else RecordManual(TEXT("sample"),Dt,Contacts,MaxSlip);
    }
    if (!Scheduled) Body->SetWheelSpinSpeed(Contacts ? TotalSpinRate/Contacts : 0.);
    if (bUltra)
    {
        TourSteering::FSteerGeometry SG;
        SG.WheelbaseM=.01*Layout.Base();
        SG.TrackM=.02*Layout.HalfTrack;
        const double Fy=Powertrain.Wheel[0].LateralN+Powertrain.Wheel[1].LateralN;
        const double Mz=Powertrain.Wheel[0].AlignTorqueNm+Powertrain.Wheel[1].AlignTorqueNm;
        const auto Fb=TourSteering::FeedbackFromTire(Fy,Mz,FMath::DegreesToRadians(double(Steer)),SG,
            TourSteering::DefaultFfbPeakTorqueNm,30.);
        // Step 3 feedback: ABS/TC pulse overlaid on the physical steering
        // torque (bounded, presentation only; physics unaffected).
        double AbsPulse=0.;
        if (Powertrain.bBrakeAbsActive || Powertrain.WheelLockedCount>.5)
        {
            const double Duty=FMath::Clamp(.25*(Powertrain.Wheel[0].BrakeAbsDuty+
                Powertrain.Wheel[1].BrakeAbsDuty+Powertrain.Wheel[2].BrakeAbsDuty+
                Powertrain.Wheel[3].BrakeAbsDuty),.15,1.);
            const double Hz=5.+9.*Duty;
            AbsPulse=.08*Duty*FMath::Sin(Time*2.*UE_DOUBLE_PI*Hz);
        }
        if (Powertrain.bAssistTcActive)
            AbsPulse+=.02*FMath::Clamp(Powertrain.AssistDriveCut,0.,1.)*
                FMath::Sin(Time*2.*UE_DOUBLE_PI*18.);
        SteeringWheelTorqueNm=FMath::Clamp(Fb.SteeringWheelTorqueNm+AbsPulse*24.,-35.,35.);
        FfbNormalized=FMath::Clamp(Fb.FfbNormalized+AbsPulse,-1.,1.);
    }
    if (Scheduled)
    {
        if (ContactSim->SubstepsLast>0) SolverSubsteps=ContactSim->SubstepsLast;
        if (PowerLog) SamplePower(Dt,Position,Velocity,Contacts,Patches,Road.Along);
    }
    else if (bUltra)
    {
        SolverSubsteps=1;
        if (TireState.bAeroGT)
        {
            const FVector Up=GetActorUpVector(),Right=GetActorRightVector();
            for (int32 I=0; I<4; ++I)
                Chassis->AddForceAtLocation(-Up*Powertrain.AeroWheelDownN[I]*100.,
                    T.TransformPosition(Layout.Axle(I)));
            Chassis->AddForce(Right*Powertrain.AeroSideN*100.);
            Chassis->AddTorqueInRadians(FVector(0.,0.,Powertrain.AeroYawMomentNm*10000.));
        }
        Chassis->AddForce(-Velocity.GetSafeNormal2D()*Powertrain.DragN*100.);
        if (!TireState.bAeroGT)
            Chassis->AddForceAtLocation(-GetActorUpVector()*Powertrain.DownN*100.,
                Position+Forward*(.40*Layout.Base()-Layout.Rear));
        if (PowerLog) SamplePower(Dt,Position,Velocity,Contacts,Patches,Road.Along);
        if (bStraightTest) FinishStraight(Time-Dt,Position,Velocity,Contacts);
    }
    else Chassis->AddForce(-Velocity*Velocity.Size()*46.);
    if (!bPhoto)
    {
        FTourLookInput Look;
        if (Live && !bInspect)
        {
            using EGlance=FTourLookInput::EGlance;
            if (Down(EKeys::C) || Down(EKeys::Gamepad_RightThumbstick)) Look.Glance=EGlance::Rear;
            else if (Down(EKeys::Q)) Look.Glance=EGlance::Left;
            else if (Down(EKeys::E)) Look.Glance=EGlance::Right;
            Look.Stick=FVector2D(Axis(EKeys::Gamepad_RightX),Axis(EKeys::Gamepad_RightY));
        }
        const bool CanOrbit=!bInspect && (Live || IsInteractiveAutoDrive());
        if (CanOrbit && PC->IsInputKeyDown(EKeys::RightMouseButton) && PC->PlayerInput)
        {
            Look.bDragging=true;
            Look.MouseDelta=FVector2D(PC->PlayerInput->GetRawKeyValue(EKeys::MouseX),
                                      PC->PlayerInput->GetRawKeyValue(EKeys::MouseY));
        }
        LastKerb=Kerb;
        const ATourDriver* FocusCar=GetFocusedCar();
        const bool bWatchingSelf=(FocusCar==this);
        const FVector FocusPos=FocusCar->GetActorLocation();
        const FVector FocusVel=FocusCar->Chassis->GetPhysicsLinearVelocity()*.01;
        const double FocusYaw=FocusCar->GetActorRotation().Yaw;
        const double FocusYawRateDeg=FocusCar->Chassis->GetPhysicsAngularVelocityInDegrees().Z;
        const double FocusKerb=FocusCar->LastKerb;
        const int32 FocusEdge=bWatchingSelf ? Road.Edge : Route.Project(FVector2D(FocusPos)).Edge;
        Chase.Update(Dt,FocusVel,FocusYaw,FocusYawRateDeg,FocusKerb,Look);
        if (CanOrbit && !bStraight && Chase.IsOrbiting())
            ClearFence(Chase,Route,FocusEdge,FVector2D(FocusPos),FocusYaw);
        if (Chase.bGlanceCut && PC->PlayerCameraManager)
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
        if (bWatchingSelf)
        {
            Instruments.LongitudinalG=Chase.LongitudinalG;
            Instruments.LateralG=Chase.LateralG;
        }
        else
        {
            const double LongAccelMps2=(Powertrain.AppliedDriveN-Powertrain.BrakeN-Powertrain.DragN)/FMath::Max(100.,BodyKg);
            const double LatAccelMps2=Chassis->GetPhysicsAngularVelocityInRadians().Z*Velocity.Size2D();
            Instruments.LongitudinalG=FMath::FInterpTo(Instruments.LongitudinalG,LongAccelMps2/9.81,double(Dt),12.);
            Instruments.LateralG=FMath::FInterpTo(Instruments.LateralG,LatAccelMps2/9.81,double(Dt),12.);
        }
        Instruments.BrakePressureFrontBar=Powertrain.BrakePressureFront;
        Instruments.BrakePressureRearBar=Powertrain.BrakePressureRear;
        Instruments.BrakePadFrontC=FMath::Max(Powertrain.Wheel[0].BrakePadC,Powertrain.Wheel[1].BrakePadC);
        Instruments.BrakeDiscFrontC=FMath::Max(Powertrain.Wheel[0].BrakeDiscSurfaceC,Powertrain.Wheel[1].BrakeDiscSurfaceC);
        Instruments.BrakeFluidC=FMath::Max(FMath::Max(Powertrain.Wheel[0].BrakeFluidC,Powertrain.Wheel[1].BrakeFluidC),
            FMath::Max(Powertrain.Wheel[2].BrakeFluidC,Powertrain.Wheel[3].BrakeFluidC));
        Instruments.BrakeFadeMin=Powertrain.BrakePadFadeMin;
        Instruments.bBrakeWarning=Powertrain.bBrakeWarning;
        Instruments.bBrakeAbs=Powertrain.bBrakeAbsActive;
        Instruments.bBrakeAssist=Powertrain.bBrakeAssistActive;
        Instruments.AbsMode=Powertrain.AbsMode ? Powertrain.AbsLevel : 0;
        Instruments.AssistPreset=Powertrain.AssistPreset;
        Instruments.LaunchStage=Powertrain.AssistLaunchStage;
        Instruments.bAssistTc=Powertrain.bAssistTcActive||Powertrain.AssistDriveCut>.01;
        Instruments.bAssistEsc=Powertrain.bAssistEscActive;
        Instruments.bAssistLaunch=Powertrain.bAssistLaunchActive;
        Instruments.bWheelLocked=Powertrain.WheelLockedCount>.5;
        Instruments.AssistDriveCut=Powertrain.AssistDriveCut;
        Instruments.AssistEscYawNm=Powertrain.AssistEscYawMomentNm;
        Instruments.AssistVectorBias=Powertrain.AssistVectorBias;
        Instruments.AssistLaunchScale=Powertrain.AssistLaunchScale;
        if (bGT3)
        {
            Instruments.Gear=Powertrain.Gear;
            Instruments.Rpm=Powertrain.EngineRpm>0. ? Powertrain.EngineRpm : Powertrain.Rpm[0];
            Instruments.ClutchEngagement=Powertrain.ClutchEngagement;
            Instruments.ShiftCut=Powertrain.ShiftCut;
            Instruments.ShiftBlip=Powertrain.ShiftBlip;
            Instruments.bLimiterActive=Powertrain.bLimiterActive;
            Instruments.bOverRevProtected=Powertrain.bOverRevProtected;
        }
        else Instruments.UpdateGear(Velocity.Dot(Forward)*3.6,Pedal);
        Sound.Profile=bGT3 ? TourSound::EVehicleProfile::GT3_V10 : TourSound::EVehicleProfile::EV_SU7Ultra;
        Sound.SpeedKph=Speed;
        Sound.Gear=Instruments.Gear;
        Sound.Rpm=Instruments.Rpm;
        Sound.RedlineRpm=Instruments.DisplayRedline;
        Sound.Throttle=ThrottleInput;
        Sound.ForwardG=Instruments.LongitudinalG;
        Sound.bPhysicsGearbox=bGT3;
        Sound.PhysicsShiftCut=bGT3 ? float(FMath::Clamp(1.-Powertrain.ShiftCut,0.,1.)) : 0.f;
        Sound.PhysicsBlip=bGT3 ? float(Powertrain.ShiftBlip) : 0.f;
        Sound.bPhysicsLimiter=bGT3 && Powertrain.bLimiterActive;
        if (!bGT3)
        {
            const double MeanMotorRpm=(FMath::Abs(Powertrain.Rpm[0])+FMath::Abs(Powertrain.Rpm[1])+FMath::Abs(Powertrain.Rpm[2]))/3.;
            Sound.MotorRpm=float(MeanMotorRpm);
            Sound.MotorLoad=float(FMath::Clamp(Powertrain.DriveW/TourUltra::FSpec::PeakW,0.,1.));
            Sound.RegenLoad=float(FMath::Clamp(Powertrain.RegenW/TourUltra::FSpec::PeakRegenW,0.,1.));
        }
        LastSoundFrame=Sound;
        PublishFocusedAudio();
        Instruments.UpdateSplit(Lap,Route.Length);
        // Active physical suspension already rolls and pitches the Chaos chassis;
        // do not stack fake camera BodyLean on top of real suspension roll.
        const FRotator VisualLean=(bUltra && !TireState.bPhysicsCompat) ? FRotator::ZeroRotator : Chase.BodyLean;
        Body->GetRootComponent()->SetRelativeLocationAndRotation(FVector(0,0,Chase.BodyHeave),VisualLean);
    }
    if (bInspect && !bPhoto)
    {
        Azimuth+=Dt*100*(Stick(Axis(EKeys::Gamepad_RightX))+Down(EKeys::Right)-Down(EKeys::Left));
        Elevation=FMath::Clamp(Elevation+Dt*48*(Stick(Axis(EKeys::Gamepad_RightY))+Down(EKeys::Up)-Down(EKeys::Down)),3.f,78.f);
        Distance=FMath::Clamp(Distance+Dt*380*(Down(EKeys::PageDown)-Down(EKeys::PageUp)),395.f,1700.f);
    }
    if (!bCircuitPhotos && !bKerbGrassPhotos && (bPhoto || bInspect))
    {
        const ATourDriver* FocusCar=GetFocusedCar();
        const FVector InspectPos=FocusCar->GetActorLocation();
        const FVector InspectFwd=FocusCar->GetActorForwardVector();
        const FRotator Aim(-Elevation,FocusCar->GetActorRotation().Yaw+Azimuth,0);
        // The GT3 chassis origin sits at its CG, 34.5 cm behind the body's
        // geometric midpoint, so shift orbit/photo targets forward to frame it.
        const double BodyCentreShift=FocusCar->Vehicle().BodyCentreCm;
        double TargetZ=bPhoto && PhotoStage>=12 && PhotoStage<14 ? -24. : bPhoto && PhotoStage>=6 ? 17. : 50.;
        double TargetX=BodyCentreShift;
        if (bReference && PhotoStage>=6 && PhotoStage<12)
        {
            TargetZ=PhotoStage<8 ? 21. : PhotoStage<10 ? 36. : 9.;
            if (PhotoStage<10) TargetX=BodyCentreShift+(PhotoStage<8 ? -4. : 5.);
        }
        const FVector Focus=InspectPos+InspectFwd*TargetX+FVector(0,0,TargetZ);
        Camera->SetWorldLocationAndRotation(Focus-Aim.Vector()*Distance,Aim);
    }
    if ((bLapTest || bProbe || bAutoDrive) && Contacts!=4) ++LostContactFrames;
    if (bAutoDrive)
    {
        PreviousSlip=MaxSlip;
        if (Racer)
            RaceStats.Record(Dt,Lap.Count,Road.Along*.01,Speed,ThrottleInput,BrakeInput,SteeringInput,
                Racer->LastTelemetry,CurrentRacecraftState);
        if (Telemetry) RecordFrame(Dt,Road,Contacts,MaxSlip,!Lap.bValid,Patches);
        if (Lap.Count!=PreviousCount)
        {
            UE_LOG(LogTemp,Display,TEXT("TOUR AI lap=%d time=%.3f s maxKph=%.1f maxError=%.3f m contactLoss=%d RTmax=%.2f LTmax=%.2f steer=%.2f..%.2f"),
                Lap.Count,Lap.Last,PeakSpeed,MaxDeviation*.01,LostContactFrames,PeakThrottle,PeakBrake,Leftmost,Rightmost);
        }
        if (IsSpectatorSession() && RaceCars.Num()>1)
        {
            CheckMultiCarCompletion();
        }
        else if (AutoLapGoal>0 && (Lap.Count>=AutoLapGoal || !Lap.bValid || Collisions || LostContactFrames
            || Time>420.*AutoLapGoal || (Telemetry && Telemetry->IsError())))
        {
            const bool Recorded=!Telemetry || (Telemetry->Close() && CaptureStations.IsEmpty());
            const bool Ok=Recorded && Lap.bValid && !Collisions && Lap.Count>=AutoLapGoal && LostContactFrames==0 && MaxDeviation<600.
                && PeakThrottle>.5f && PeakBrake>.05f && Leftmost<-.05f && Rightmost>.05f;
            UE_LOG(LogTemp,Display,TEXT("TOUR AI %s laps=%d station=%.1f m time=%.3f s"),
                Ok?TEXT("PASS"):TEXT("FAIL"),Lap.Count,Road.Along*.01,Time);
            FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);
        }
    }
    // Same full-throttle lane change and brake schedule. Ultra reaches ~160 km/h
    // before the reversal and needs more than three seconds to stop.
    if (bProbe && Time-Dt+1.e-6>=(bUltra ? 10.5 : 9.))
    {
        const bool Ok=(!bUltra || (PeakSpeed>140. && Position.X-BrakeStation<9500.))
            && LostContactFrames==0 && PeakSpeed>70. && Speed<1. && BrakeStation>0 && OnRoad && PeakYaw>1.;
        UE_LOG(LogTemp,Display,TEXT("TOUR PROBE %s ticks=%d dtMs=%.4f..%.4f maxKph=%.3f yawDegS=%.3f offsetM=%.3f brakeXM=%.3f finalKph=%.3f contactLoss=%d"),
            Ok?TEXT("PASS"):TEXT("FAIL"),Ticks,MinDt*1000.,MaxDt*1000.,PeakSpeed,PeakYaw,(Position.Y-Grid.Y)*.01,
            (Position.X-BrakeStation)*.01,Speed,LostContactFrames);
        FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);
    }
    if (bLapTest)
    {
        if (Lap.Count || Time>420. || !Lap.bValid || MaxDeviation>600.)
        {
            const bool Ok=Lap.Count==1 && LostContactFrames==0 && MaxDeviation<600.;
            UE_LOG(LogTemp,Display,TEXT("TOUR LAP %s time=%.3f s station=%.1f m maxError=%.3f m contactLoss=%d ticks=%d dtMs=%.4f..%.4f"),
                Ok?TEXT("PASS"):TEXT("FAIL"),Lap.Last,Road.Along*.01,MaxDeviation*.01,LostContactFrames,Ticks,MinDt*1000.,MaxDt*1000.);
            FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);
        }
    }
    if (bTest && Time>4.5f)
    {
        const bool Ok=Contacts==4 && Position.X>1000. && Speed<10. && FMath::Abs(Position.Z-50.)<5.;
        UE_LOG(LogTemp,Display,TEXT("TOUR SMOKE %s contacts=%d pos=%s speed=%.2f"),Ok?TEXT("PASS"):TEXT("FAIL"),Contacts,*Position.ToString(),Speed);
        FPlatformMisc::RequestExitWithStatus(false,Ok?0:1);
    }
}

#if WITH_DEV_AUTOMATION_TESTS
IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourChecks,"UnrealTour.Drive.GripAndTiming",EAutomationTestFlags::EditorContext|EAutomationTestFlags::EngineFilter)
bool FTourChecks::RunTest(const FString&)
{
    using namespace TourDrive;
    TestTrue(TEXT("Airborne tires have no grip"),ContactForce(0,500,1,true).IsZero());
    const auto Mixed=ContactForce(3200,4500,.1,true);
    TestTrue(TEXT("Combined forces stay within grip"), Mixed.Size()<=4288.001 && Mixed.Y<0);
    TestTrue(TEXT("Grass reduces grip"),ContactForce(3200,5000,0,false).Size()<Mixed.Size());
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute R;
    R.Init(Samples,ATourTrack::HalfWidth);
    TestTrue(TEXT("Grid on route"),R.At(0).Equals(FVector2D(Grid),.1));
    TestTrue(TEXT("Start is tangent to +X"),R.Project(FVector2D(Grid)).Tangent.X>.999);
    TestTrue(TEXT("A tire can touch runoff independently"),
        R.Project(FVector2D(Grid)+FVector2D(0,R.HalfWidth+2),0).Distance>R.HalfWidth);
    TestTrue(TEXT("Remainder wraps to last segment"),R.At(-50).Equals(R.At(R.Length-50),.01));
    FLap L;
    L.Advance(.04,R.Length-75,R.Length,true);
    L.Advance(.04,15,R.Length,true);
    TestEqual(TEXT("Reversing over grid gives no lap"),L.Count,0);
    L.ResetRun();
    const int32 N=Samples.Num();
    for (int32 Lap=0; Lap<2; ++Lap)
    {
        for (int32 I=1; I<=N; ++I)
        {
            const FVector2D P(Samples[I%N]);
            const auto OnRoute=R.Project(P);
            if (OnRoute.Distance>.1 || !OnRoute.Point.Equals(P,.1))
            {
                AddError(TEXT("Route projection left the centerline"));
                return false;
            }
            L.Advance(.1, OnRoute.Along, R.Length, Lap!=0 || I!=N/2);
        }
        TestEqual(TEXT("Invalid lap then clean lap"),L.Count,Lap);
    }
    TestTrue(TEXT("Accurate lap time"),FMath::IsNearlyEqual(L.Best,.1*N,.001));
    L.ResetRun();
    L.Advance(.01,R.Length*.25,R.Length,true);
    TestFalse(TEXT("Jumping ahead invalidates the lap"),L.bValid);
    TestTrue(TEXT("Restart retains the best lap"),L.Best>0.);
    L.ResetRun();
    L.Advance(.10,0.,R.Length,true);
    L.Advance(.01,500.,R.Length,true);
    TestTrue(TEXT("50 m/s after a long frame stays valid"),L.bValid);
    L.Advance(.10,1000.,R.Length,true);
    TestFalse(TEXT("A long next frame cannot excuse a teleport"),L.bValid);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTourTrackLimitsTest,"UnrealTour.Drive.TrackLimits",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FTourTrackLimitsTest::RunTest(const FString&)
{
    using namespace TourDrive;
    TArray<FVector> Samples;
    ATourTrack::BuildCenterline(Samples);
    FRoute R;
    R.Init(Samples,ATourTrack::HalfWidth);
    const TourCircuit::FLayout Course;

    auto EvalCar = [&](FTrackLimits& Limits, double Dt, double Station, double LatOffsetCm)
    {
        const int32 EdgeIdx=Course.Sample(Station);
        const FVector Center=Course.At(EdgeIdx);
        const FVector Fwd=Course.Along(EdgeIdx);
        const FVector Right=Course.Right(EdgeIdx);
        const FVector2D Pos2D(Center.X+Right.X*LatOffsetCm,Center.Y+Right.Y*LatOffsetCm);
        const FVector2D Fwd2D=FVector2D(Fwd.X,Fwd.Y).GetSafeNormal();
        const FVector2D Right2D(-Fwd2D.Y,Fwd2D.X);
        constexpr double Front=138., Rear=132., HalfTrack=92.;
        const double LongOff[4]={Front,Front,-Rear,-Rear};
        const double LatOff[4]={-HalfTrack,HalfTrack,-HalfTrack,HalfTrack};
        double Excess[4]={};
        for (int32 I=0; I<4; ++I)
        {
            const FVector2D WPos=Pos2D+Fwd2D*LongOff[I]+Right2D*LatOff[I];
            const auto WP=R.Project(WPos,EdgeIdx);
            const double HalfW=TourCircuit::FLayout::Width(WP.Edge);
            const double Across=FVector2D::CrossProduct(WP.Tangent,WPos-WP.Point);
            const double Probe=Across>=0. ? (HalfW+51.5) : -(HalfW+51.5);
            const bool bKerb=FTourChaseCamera::KerbAt(WP.Along,Probe,HalfW)>.05;
            const double Edge=HalfW+(bKerb ? FTrackLimits::KerbWidthCm : 0.)+FTrackLimits::TireTreadHalfCm;
            Excess[I]=WP.Distance-Edge;
        }
        return Limits.Update(Dt,Excess);
    };

    // 1. Normal driving on Hamilton Straight stays valid.
    FTrackLimits Limits;
    FLap Lap;
    Lap.ResetRun();
    const double StraightHalfW=TourCircuit::FLayout::Width(Course.Sample(10000.));
    TestTrue(TEXT("Centerline driving stays valid"),EvalCar(Limits,.05,10000.,0.));
    // 2. Two wheels over the white line on a straight (inner 2 wheels still on asphalt) stays valid.
    TestTrue(TEXT("Two wheels over white line stays valid (FIA rule)"),EvalCar(Limits,.05,10000.,StraightHalfW));

    // 3. Drive smoothly from grid to Abbey (Bend 0) and ride the legal apex kerb:
    // car center is past asphalt HalfWidth, yet inner wheels remain on asphalt/kerb -> strictly legal!
    const auto& Bend=Course.Bends[0];
    const double ApexStation=(Bend.Entry+Bend.Exit)*.5;
    const double ApexHalfW=TourCircuit::FLayout::Width(Course.Sample(ApexStation));
    const double InsideSign=Bend.SignedAngle>=0. ? 1. : -1.;
    for (double S=200.; S<ApexStation; S+=200.)
        Lap.Advance(.05,S,R.Length,true);
    for (int32 K=0; K<10; ++K)
    {
        const bool Ok=EvalCar(Limits,.05,ApexStation,InsideSign*(ApexHalfW+85.));
        TestTrue(TEXT("Riding legal painted kerb stays valid"),Ok);
        Lap.Advance(.05,ApexStation+K*50.,R.Length,Ok);
    }
    TestTrue(TEXT("Lap remains valid after kerb riding"),Lap.bValid);

    // 4. Brief <0.25s tiny 4-wheel graze does not falsely invalidate.
    Limits.Reset();
    const double SlightOut=StraightHalfW+92.+FTrackLimits::TireTreadHalfCm+25.; // all 4 wheels 25cm past white line
    TestTrue(TEXT("Single-frame 25cm graze absorbed by debounce"),EvalCar(Limits,.05,12000.,SlightOut));
    TestTrue(TEXT("Returning to asphalt resets debounce"),EvalCar(Limits,.05,12100.,0.));

    // 5. Sustained >=0.25s 4-wheel off-track excursion invalidates the lap.
    Limits.Reset();
    bool SustainedOk=true;
    for (int32 K=0; K<6; ++K) SustainedOk=EvalCar(Limits,.05,13000.+K*40.,SlightOut);
    TestFalse(TEXT("Sustained 4-wheel off-track triggers invalid"),SustainedOk);
    Lap.Advance(.05,13300.,R.Length,SustainedOk);
    TestFalse(TEXT("Lap marked invalid after sustained 4-wheel off-track"),Lap.bValid);

    // 6. Deep 4-wheel corner cut (>=1.0 m beyond limit) invalidates immediately.
    Limits.Reset();
    const double DeepCut=StraightHalfW+92.+FTrackLimits::TireTreadHalfCm+120.;
    TestFalse(TEXT("Deep 4-wheel corner cut invalidates immediately"),EvalCar(Limits,.01,15000.,DeepCut));

    // 7. Crossing Start/Finish resets cleanly so the next lap starts valid and counts cleanly.
    Limits.Reset();
    Lap.Advance(.05,R.Length-150.,R.Length,true);
    Lap.Advance(.05,50.,R.Length,true);
    TestTrue(TEXT("Crossing Start/Finish resets Lap.bValid for the next lap"),Lap.bValid);
    TestEqual(TEXT("Invalidated lap did not increment completed count"),Lap.Count,0);
    // Complete a full clean lap after reset and confirm it is credited.
    for (int32 I=1; I<=Samples.Num(); ++I)
    {
        const auto OnRoute=R.Project(FVector2D(Samples[I%Samples.Num()]));
        Lap.Advance(.1,OnRoute.Along,R.Length,true);
    }
    TestTrue(TEXT("Subsequent clean lap stays valid"),Lap.bValid);
    TestEqual(TEXT("Subsequent clean lap is credited"),Lap.Count,1);
    return true;
}
#endif
