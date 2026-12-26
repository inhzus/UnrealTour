#include "TourMode.h"
#include "Mode/TourModeInternal.h"
#include "Audio/TourAudioComponent.h"
#include "Menu/TourMenuStage.h"
#include "Menu/TourMenuUI.h"
#include "Rendering/TourLookDev.h"
#include "Track/TourTrack.h"
#include "Vehicle/TourCarBody.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "Vehicle/Physics/TourContactSim.h"
#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Components/DecalComponent.h"
#include "PhysicsEngine/BodySetup.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "TourGroundCheck.h"
#include "TourC4Replay.h"
#endif

ATourMode::ATourMode()
{
    DefaultPawnClass = ATourDriver::StaticClass();
    HUDClass = ATourDisplay::StaticClass();
}

void ATourMode::InitGame(const FString& Map, const FString& Options, FString& Error)
{
    Super::InitGame(Map, Options, Error);
    const TourTrackRegistry::ETourCircuitId SelectedId = TourTrackRegistry::SelectedFromCommandLine().CircuitId;
    if (ATourTrack* Track = GetWorld()->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity))
    {
        Track->SetTrackId(SelectedId);
        Track->FinishSpawning(FTransform::Identity);
    }
}

void ATourMode::RestartPlayer(AController* Player)
{
    // Optional bounded AI test. Change the initial grid slot only.
    double Offset = 0.;
    int32 Laps = 0;
    if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourAILaps="), Laps) && Laps > 0)
        FParse::Value(FCommandLine::Get(), TEXT("TourAIGridOffsetM="), Offset);
    FTransform StartTx(TourModeInternal::GridOrigin);
    if (!FParse::Param(FCommandLine::Get(), TEXT("TourStraight")))
    {
        for (TActorIterator<ATourTrack> It(GetWorld()); It; ++It)
        {
            StartTx = It->GetStartGridTransform(51.0);
            break;
        }
    }
    const FVector RightVec = StartTx.GetRotation().GetRightVector();
    StartTx.AddToTranslation(RightVec * (100. * FMath::Clamp(Offset, -4., 4.)));
    RestartPlayerAtTransform(Player, StartTx);
}

ATourDriver::ATourDriver()
{
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PrePhysics;
    PrimaryActorTick.bTickEvenWhenPaused = true;
    Chassis = CreateDefaultSubobject<UBoxComponent>(TEXT("Chassis"));
    SetRootComponent(Chassis);
    Chassis->InitBoxExtent(FVector(244, 98, 33));
    Chassis->SetCollisionProfileName(TEXT("PhysicsActor"));
    Chassis->SetSimulatePhysics(true);
    // Disable Chaos auto-sleep: TourContactSim cancels gravity every substep,
    // so Chaos sleep/wake transitions at |v| < 1 cm/s otherwise skip gravity on
    // the wake tick and cause a continuous stationary vertical bounce loop.
    Chassis->BodyInstance.SleepFamily = ESleepFamily::Custom;
    Chassis->BodyInstance.CustomSleepThresholdMultiplier = 0.f;
    // [Real/Step 12] Zero artificial chassis angular damping (0.0 s^-1): roll,
    // pitch, and yaw damping emerge purely from physical suspension dampers
    // (Ohlins TTX36 / SU7 dampers), tire cornering stiffness, and aero moments.
    Chassis->SetAngularDamping(float(TourContact::DefaultAngularDampingPerS));
    Chassis->SetLinearDamping(.008f);
    Chassis->SetUseCCD(true);
    // Optional welded offset collision hull (disabled/unwelded for centered SU7,
    // welded at +34.5 cm forward with bContributeToMass=false for Huracan GT3).
    ChassisCollider = CreateDefaultSubobject<UBoxComponent>(TEXT("ChassisCollider"));
    ChassisCollider->SetupAttachment(Chassis);
    ChassisCollider->InitBoxExtent(FVector(1., 1., 1.));
    ChassisCollider->SetSimulatePhysics(false);
    ChassisCollider->BodyInstance.bAutoWeld = true;
    ChassisCollider->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Follow"));
    Camera->SetupAttachment(Chassis);
    Camera->SetAbsolute(false, true, false);
    Camera->SetFieldOfView(80.f);
    Camera->SetRelativeLocation(FVector(-660, 0, 220));
    Camera->SetWorldRotation(FRotator(-12, 0, 0));
    FTourLookDev::ConfigureCameraPostProcess(Camera->PostProcessSettings);
}

const TourPerf::FTourPerfOverlayStats& ATourDriver::GetPerfOverlayStats() const
{
    static const TourPerf::FTourPerfOverlayStats EmptyStats;
    return PerfOverlay ? PerfOverlay->GetStats() : EmptyStats;
}

void ATourDriver::PossessedBy(AController* NewController)
{
    Super::PossessedBy(NewController);
    if (!bParticipantCar)
        SanitizePlayerDebugBindings(Cast<APlayerController>(NewController));
}

void ATourDriver::BeginPlay()
{
    Super::BeginPlay();
    if (bParticipantCar) return;
    SanitizePlayerDebugBindings(Cast<APlayerController>(GetController()));
    SessionOwner = this;
    PerfOverlay = MakeUnique<TourPerf::FTourPerfOverlayCollector>(true);
#if WITH_DEV_AUTOMATION_TESTS
    extern void StartDisplayProbe(ATourDriver&);
    if (!GIsEditor) StartDisplayProbe(*this);
#endif
    for (TActorIterator<ATourTrack> It(GetWorld()); It; ++It) { Circuit = *It; break; }
    FWorldDelegates::OnWorldPostActorTick.AddUObject(this, &ATourDriver::PoseWheels);
    // Load persisted menu selections (default < user < CLI) for every standalone
    // session so the next drive honours the last menu choice.
    LoadResolvedSettings();
    TourMenu::SetSettingsHook([](ATourDriver& Driver)
    {
        Driver.OpenSettings();
        return Driver.IsSettingsOpen();
    });
    const TCHAR* CmdLine = FCommandLine::Get();
    bMenuNoSave = FParse::Param(CmdLine, TEXT("TourNoMenuSave"));
    // Main menu is opt-in with -TourMenu. Tests, photos and bounded AI runs
    // always bypass it so existing automation keeps its direct grid start.
    bool bWantMenu = false;
    if (!GIsEditor && GetWorld()->WorldType == EWorldType::Game &&
        FParse::Param(CmdLine, TEXT("TourMenu")) && !FParse::Param(CmdLine, TEXT("TourDirect")))
    {
        int32 Laps = 0;
        const bool bAutomation = FParse::Param(CmdLine, TEXT("TourSmoke")) || FParse::Param(CmdLine, TEXT("TourProbe"))
            || FParse::Param(CmdLine, TEXT("TourLapTest")) || FParse::Param(CmdLine, TEXT("TourPhoto"))
            || FParse::Param(CmdLine, TEXT("TourStraightTest")) || FParse::Param(CmdLine, TEXT("TourSequence"))
            || FParse::Param(CmdLine, TEXT("TourLookShots")) || FParse::Param(CmdLine, TEXT("TourMeasure"))
            || FParse::Param(CmdLine, TEXT("TourGroundCheck")) || FParse::Param(CmdLine, TEXT("TourC4Replay"))
            || FParse::Param(CmdLine, TEXT("TourKestrel")) || FParse::Param(CmdLine, TEXT("TourSettingsShot"))
            || (FParse::Value(CmdLine, TEXT("TourAILaps="), Laps) && Laps > 0);
        bWantMenu = !bAutomation;
    }
    // Keep deterministic test/benchmark runs independent of saved MainMenu.ini
    // (defaults + explicit CLI overrides only), matching TourSettings behaviour.
    if (SettingsCli.bIgnoreUserSettings && !bWantMenu)
    {
        const TourMenu::FConfigValues Defaults = TourMenu::ReadConfigFile(TourMenu::DefaultMenuConfigPath());
        const TourMenu::FConfigValues EmptyUser;
        const TourMenu::FConfigValues Cli = TourMenu::CliConfig();
        TourMenu::ResolveConfig(Menu, Defaults, EmptyUser, Cli, &MenuSettingsCommand);
    }
    else
    {
        const TourMenu::FConfigValues Defaults = TourMenu::ReadConfigFile(TourMenu::DefaultMenuConfigPath());
        TourMenu::FConfigValues User = TourMenu::ReadConfigFile(TourMenu::UserMenuConfigPath());
        if (User.Track.IsEmpty() && bSettingsLoadedFile && !Settings.SelectedTrack.IsEmpty())
            User.Track = Settings.SelectedTrack;
        const TourMenu::FConfigValues Cli = TourMenu::CliConfig();
        TourMenu::ResolveConfig(Menu, Defaults, User, Cli, &MenuSettingsCommand);
        Menu.Clock = 0.;
        Menu.Status.Reset();
        Menu.StatusUntil = -1.;
    }
    Settings.SelectedTrack = TourMenu::GetTrack(Menu).Id;
    if (bWantMenu)
    {
        ApplyRuntimeSettings(true, nullptr);
        EnterMenu();
        return;
    }
    InitDrive();
}

TourTrackRegistry::ETourCircuitId ATourDriver::ActiveTrackId() const
{
    return IsValid(Circuit) ? Circuit->GetTrackId() : TourTrackRegistry::ETourCircuitId::SilverstoneGP;
}

bool ATourDriver::EnsureActiveTrack(TourTrackRegistry::ETourCircuitId TargetId)
{
    if (IsValid(Circuit) && Circuit->GetTrackId() == TargetId)
        return true;
    UWorld* World = GetWorld();
    if (!World) return false;
    if (ContactSim) { ContactSim->Stop(); ContactSim.Reset(); }
    if (IsValid(Circuit))
    {
        Circuit->Destroy();
        Circuit = nullptr;
    }
    ATourTrack* NewTrack = World->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity);
    if (!NewTrack) return false;
    NewTrack->SetTrackId(TargetId);
    NewTrack->FinishSpawning(FTransform::Identity);
    Circuit = NewTrack;
    FTourLookDev::SetCloudsVisible(World, Settings.bClouds);
    if (bMenu)
    {
        Circuit->SetTrackRenderingVisible(MenuPage == TourMenu::EPage::Track);
        MenuTrackShowcaseState.Reset();
    }
    UE_LOG(LogTemp, Display, TEXT("TOUR active track swapped to %s"),
        *TourTrackRegistry::ById(TargetId).TrackId.ToString());
    return true;
}

void ATourDriver::InitDrive()
{
    // Reset per-session state so a menu-driven start (including after returning
    // to the menu with M) is identical to the original BeginPlay path.
    DestroyGridParticipants();
    bMenu = false;
    PauseMenu.Close();
    PauseGamepadNav.Reset();
    bPauseTransitionFrame = false;
    SetDrivePauseWorldState(false);
    if (PerfOverlay)
    {
        PerfOverlay->Reset();
        PerfOverlay->SetEnabled(Settings.PerfOverlay != TourSettings::EPerfOverlayMode::Off);
    }
    bInputReady = false;
    bUltra = bStraight = false;
    bBrakeAssistAid = false;
    GripScale = 1.;
    ThrottleInput = BrakeInput = SteeringInput = 0.f;
    AutoBrakeAidPedal = 0.;
    AutoBrakeAssistState = {};
    LastCueBrakeEnv = TourBrakePlanner::FBrakeEnvelope::GT3Race();
    ManualDriverSteerDeg = 0.f;
    CountersteerAssistState.Reset();
    Speed = 0.;
    bAutoDrive = bRunning = false;
    bRecovering = bWrongWay = bInspect = false;
    bTest = bLapTest = bPhoto = bProbe = bStraightTest = false;
    Time = 0.;
    AutoLapGoal = 0; SpeedCap = 173; Collisions = 0;
    CarContacts = 0; SevereCarCollisions = 0; LastCarContactTime = -10.;
    LostContactFrames = 0; MaxDeviation = 0.; MaxDrift = 0.;
    PeakSpeed = PeakYaw = 0.; BrakeStation = -1.;
    MinDt = 1.; MaxDt = 0.; Ticks = 0;
    PeakThrottle = PeakBrake = Leftmost = Rightmost = 0.f;
    LastProgress = StalledSeconds = 0.;
    FocusCarIndex = 0;
    LastKerb = 0.;
    LastSoundFrame = {};
    LastAudioFocusCarIndex = 0;
    LastAudioRpm = 950.;
    LastAudioRivalIndices.Reset();
    LastImpactAudioTime = -10.;
    LastGlobalImpactAudioTime = -10.;
    LastGlobalImpactIntensity = 0.f;
    bMultiCarFinished = false;
    StartSequence.SkipImmediate();
    bStartSequenceEnabled = false;
    RacecraftMemory = {};
    CurrentRacecraftState = TourRace::ERacecraftState::FreeAir;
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

    const TCHAR* CmdLine = FCommandLine::Get();
    bStraight = FParse::Param(CmdLine, TEXT("TourStraight"));
    bStraightTest = FParse::Param(CmdLine, TEXT("TourStraightTest"));
    bLapTest = FParse::Param(CmdLine, TEXT("TourLapTest"));
    bProbe = FParse::Param(CmdLine, TEXT("TourProbe"));
    bPhoto = FParse::Param(CmdLine, TEXT("TourPhoto"));
    bTest = FParse::Param(CmdLine, TEXT("TourSmoke"));

    // Single-car automation/smoke/straight modes always stay Solo to preserve all existing gates.
    const bool bSingleCarAutomation = bTest || bProbe || bLapTest || bPhoto || bStraight || bStraightTest
        || FParse::Param(CmdLine, TEXT("TourManualReplay")) || FParse::Param(CmdLine, TEXT("TourGroundCheck"))
        || FParse::Param(CmdLine, TEXT("TourC4Replay"));
    TourMenu::FMenuState SessionMenu = Menu;
    if (bSingleCarAutomation)
        TourMenu::SetRaceMode(SessionMenu, TourMenu::ERaceMode::Solo);
    ActiveRaceMode = SessionMenu.RaceMode;

    // Ensure the world track actor matches the selected circuit and build its 3D route & sectors.
    // On direct launches, explicit -TourTrack= / -Track= CLI overrides take precedence;
    // when launched from the live Main Menu, CLI already seeded startup state while live user
    // circuit switches in Menu remain authoritative.
    TourTrackRegistry::ETourCircuitId TargetTrackId = TourMenu::GetTrack(SessionMenu).CircuitId;
    if (!bStartedFromMenu)
    {
        FString CliTrack;
        if (!FParse::Value(CmdLine, TEXT("TourTrack="), CliTrack) || CliTrack.IsEmpty())
            FParse::Value(CmdLine, TEXT("Track="), CliTrack);
        if (!CliTrack.IsEmpty())
        {
            if (const TourTrackRegistry::FTourTrackDescriptor* Found = TourTrackRegistry::Find(CliTrack))
                TargetTrackId = Found->CircuitId;
        }
    }
    bStartedFromMenu = false;
    EnsureActiveTrack(TargetTrackId);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> ActiveSurvey =
        IsValid(Circuit) ? Circuit->GetSurvey() : TourTrackRegistry::GetSurvey(TargetTrackId);
    const TourTrackRegistry::FTourTrackDescriptor& ActiveDesc = TourTrackRegistry::ById(TargetTrackId);
    Route.InitFromSurvey(ActiveSurvey);
    Instruments.ConfigureSectorFractions(ActiveDesc.SectorFractions[0], ActiveDesc.SectorFractions[1]);

    FString CliGridSpec;
    FParse::Value(CmdLine, TEXT("TourGridCars="), CliGridSpec, false);
    const TArray<TourRace::FGridSlotSpec> GridSpec = TourRace::BuildGrid(SessionMenu, CliGridSpec, &ActiveSurvey.Get());
    ActiveGridSlot = GridSpec[0];
    DriverIdentity = ActiveGridSlot.Identity;

    // Position Car 0 on its staggered grid slot in multi-car sessions (Solo keeps exact Grid).
    if (GridSpec.Num() > 1 && !bStraight)
    {
        const FTransform SlotTx = TourRace::ComputeGridTransform(Route, ActiveGridSlot, TourModeInternal::GridOrigin.Z);
        SetActorLocationAndRotation(SlotTx.GetLocation(), SlotTx.GetRotation().Rotator(),
            false, nullptr, ETeleportType::TeleportPhysics);
        Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
        Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
        Lap.ResetGridSlot(ActiveGridSlot.StationOffsetM * 100., Route.Length);
    }

    const TourMenu::FVehicleEntry& CarMenuEntry = TourModeInternal::FindMenuVehicleEntry(DriverIdentity.VehicleId, SessionMenu);
    const TourVehicleRegistry::FVehicleEntry* RequestedCar = TourVehicleRegistry::Find(CarMenuEntry.RegistryId);
    const FTransform BodyTx(GetActorRotation(), GetActorLocation());
    Body = GetWorld()->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), BodyTx, this);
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
        if (const TourMenu::FPaintVariant* Paint = TourModeInternal::FindMenuPaintVariant(CarMenuEntry, DriverIdentity.PaintId))
        {
            Body->SetPaintVariant(Paint->Color, Paint->Metallic, Paint->Roughness, Paint->Coat, Paint->CoatRoughness);
            DriverIdentity.AccentColor = Paint->Color;
        }
    }
    const bool bLegacy = FParse::Param(CmdLine, TEXT("TourLegacy"));
    bUltra = Body && (bGT3 || (!Body->IsKestrel() && !bLegacy));
    Instruments.DisplayRedline = CarSpec.RedlineRpm;
    ConfigureChassisCollider(CarSpec);
    Powertrain = {};
    ApplyRuntimeSettings(true, nullptr);
    Chassis->SetMassOverrideInKg(NAME_None, bUltra ? TireState.Profile.MassKg : TourModeInternal::LegacyCarMassKg);
    if (bUltra)
    {
        Chassis->SetLinearDamping(0.f);
        UE_LOG(LogTemp, Display, TEXT("TOUR grip scale %.3f"), GripScale);
    }
    // Follow the visual shell's heave and roll, including the static mesh path.
    if (auto* Shadow = FTourLookDev::AttachCarGroundingShadow(Body.Get()))
    {
        // M_ContactAO was authored for a 270 x 164 cm footprint centered at +5 cm.
        const auto& Layout = Body->Layout();
        const double Stretch = Layout.Base() / KestrelLayout.Base();
        Shadow->SetRelativeScale3D(FVector(1., Layout.HalfTrack / KestrelLayout.HalfTrack, Stretch));
        Shadow->SetRelativeLocation(FVector((Layout.Front - Layout.Rear) * .5 - 3. * Stretch, 0., -50.));
    }
    RebuildSharedBrakePlan();
    if (bUltra && !bStraight && Circuit) ContactSim = MakeShared<FTourContactSim>(*this);
    InitHardwareWheelDevice();
    UE_LOG(LogTemp, Display, TEXT("TOUR circuit %.2f m, %d stations"), Route.Length / 100., ActiveSurvey->NumSamples());
    InitDriveAudio();
#if WITH_DEV_AUTOMATION_TESTS
    FString Capture;
    if (bStraight && !GIsEditor && FParse::Value(CmdLine, TEXT("TourC4Replay="), Capture, false))
        Replay = FTourC4Replay::Create(*this, Capture);
    if (FParse::Param(CmdLine, TEXT("TourGroundCheck")) && Body)
    {
        GroundCheck = MakeShared<FTourGroundCheck>(*this);
    }
#endif
    if (!GIsEditor && GetWorld()->WorldType == EWorldType::Game && !(bTest || bProbe || bLapTest || bPhoto))
    {
        FParse::Value(CmdLine, TEXT("TourAILaps="), AutoLapGoal);
        const bool bSpectateMode = (ActiveRaceMode == TourMenu::ERaceMode::Spectate);
        bAutoDrive = bSpectateMode || (ActiveRaceMode == TourMenu::ERaceMode::Solo && (FParse::Param(CmdLine, TEXT("TourAI")) || AutoLapGoal > 0));
        if (bAutoDrive)
        {
            const bool Capped = FParse::Value(CmdLine, TEXT("TourCap="), SpeedCap);
            const bool bTourAI = bSpectateMode || FParse::Param(CmdLine, TEXT("TourAI"));
            // Preserve the bounded AutoDrive benchmark. -TourAI and Spectate select
            // the interactive racing driver, optionally recording for N laps.
            if (bTourAI)
            {
                SpeedCap = Capped ? FMath::Max(100, SpeedCap) :
                    (Settings.AiSpeedCapKph > 0 ? FMath::Clamp(Settings.AiSpeedCapKph, 100, 173) : 0);
                TourDrive::FVehicleEnvelope Car;
                if (bGT3) Car.UseGT3(GripScale, TireState);
                else if (bUltra) Car.UseUltra(GripScale, bPhysicsCompat, *Settings.BrakeMode);
                else Car.Mass = TourModeInternal::LegacyCarMassKg;
                Car.HalfWidth = FMath::Max(Car.HalfWidth, .01 * Chassis->GetScaledBoxExtent().Y);
                const TourDrive::EAIDifficulty Diff = TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty);
                Racer.Emplace().Plan(Route, Car, SpeedCap, Diff, DriverIdentity.Personality);
            }
            else
            {
                if (!Capped && Settings.AiSpeedCapKph > 0) SpeedCap = Settings.AiSpeedCapKph;
                SpeedCap = FMath::Clamp(SpeedCap, 100, 173);
            }
            if (bSpectateMode) Chassis->SetNotifyRigidBodyCollision(true);
            if (AutoLapGoal > 0 && !bSpectateMode) StartRecording();
            UE_LOG(LogTemp, Display, TEXT("TOUR AI enabled, mode=%s lap goal=%d (0 = unlimited), cap=%d (0 = uncapped), driver=%s, difficulty=%s, personality=%s"),
                *TourMenu::RaceModeId(ActiveRaceMode), AutoLapGoal, SpeedCap, Racer ? TEXT("racing") : TEXT("benchmark"),
                TourDrive::DifficultyName(TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty)),
                TourDrive::PersonalityName(DriverIdentity.Personality));
        }
    }
    if ((bStraightTest && (!bStraight || !bUltra)) || (bStraight && (bTest || bProbe || bPhoto || bLapTest || bAutoDrive)))
    {
        UE_LOG(LogTemp, Error, TEXT("TourStraightTest needs -TourStraight and Ultra. Do not combine straight and circuit modes."));
        FPlatformMisc::RequestExitWithStatus(false, 1);
        return;
    }
    if (!GIsEditor && IsManualDrive() && !bStraight && !FParse::Param(CmdLine, TEXT("TourGroundCheck")))
    {
        bool bManualReplay = false;
#if WITH_DEV_AUTOMATION_TESTS
        bManualReplay = FParse::Param(CmdLine, TEXT("TourManualReplay")) && FParse::Param(CmdLine, TEXT("nullrhi"));
        if (bManualReplay) ManualReplay.Emplace();
#endif
        Chassis->SetNotifyRigidBodyCollision(true);
        ManualLog.Open(bManualReplay);
    }
    if (bUltra) BeginPowerLog();

    RaceCars.Add(this);
    CarIdentities.Add(DriverIdentity);
    if (GridSpec.Num() > 1 && !bStraight)
    {
        Chassis->SetNotifyRigidBodyCollision(true);
        SpawnGridParticipants(GridSpec);
    }

    bStartSequenceEnabled = TourStart::ShouldEnableFromCommandLine(
        CmdLine, GIsEditor, bTest, bProbe, bLapTest, bPhoto, bStraight, bStraightTest, AutoLapGoal);
    StartSequence.Reset(bStartSequenceEnabled);

    UE_LOG(LogTemp, Display, TEXT("TOUR drivetrain=%s"), bUltra ? CarSpec.DriveLog : TEXT("Legacy"));
    UE_LOG(LogTemp, Display, TEXT("TOUR ready, body=%d mass=%.1f raceMode=%s cars=%d"),
        IsValid(Body.Get()), Chassis->GetMass(), *TourMenu::RaceModeId(ActiveRaceMode), RaceCars.Num());
}

void ATourDriver::ConfigureChassisCollider(const TourVehicleRegistry::FVehicleEntry& CarSpec)
{
    const FVector ExtentCm = !CarSpec.CollisionExtentCm.IsZero()
        ? CarSpec.CollisionExtentCm
        : TourVehicleRegistry::DefaultSU7CollisionExtentCm;
    const FVector OffsetCm = CarSpec.CollisionCenterOffsetCm;
    // Keep Chassis centered at actor CG origin with exact vehicle extents so Chaos
    // mass/inertia and GetScaledBoxExtent() stay exact for every subsystem.
    Chassis->SetBoxExtent(ExtentCm, false);
    Chassis->BodyInstance.InertiaTensorScale =
        TourVehicle::FSuspensionSpec::ForVehicle(CarSpec.Model).InertiaTensorScale;
    if (ChassisCollider && !OffsetCm.IsNearlyZero(1.e-3))
    {
        // Mass-only carrier on Chassis at (0,0,0): exact 42/58 CG & diagonal box
        // inertia, zero collision contacts on the unshifted mass box.
        Chassis->SetCollisionEnabled(ECollisionEnabled::PhysicsOnly);
        Chassis->SetCollisionResponseToAllChannels(ECR_Ignore);
        // Welded offset hull aligned to SM_GT3_Shell geometric center (+34.5 cm):
        // bContributeToMass=false keeps COM & inertia 100% anchored at the 42/58 CG.
        Chassis->BodyInstance.UnWeld(&ChassisCollider->BodyInstance);
        ChassisCollider->SetRelativeLocation(OffsetCm);
        ChassisCollider->SetBoxExtent(ExtentCm, false);
        if (UBodySetup* ColliderSetup = ChassisCollider->GetBodySetup())
        {
            for (FKBoxElem& Elem : ColliderSetup->AggGeom.BoxElems)
                Elem.SetContributeToMass(false);
        }
        ChassisCollider->SetCollisionProfileName(TEXT("PhysicsActor"));
        ChassisCollider->SetUseCCD(true);
        ChassisCollider->SetNotifyRigidBodyCollision(true);
        ChassisCollider->RecreatePhysicsState();
        Chassis->BodyInstance.UpdateMassProperties();
    }
    else
    {
        // SU7 & centered-hull vehicles: Chassis directly owns the centered PhysicsActor box.
        if (ChassisCollider)
        {
            Chassis->BodyInstance.UnWeld(&ChassisCollider->BodyInstance);
            ChassisCollider->SetRelativeLocation(FVector::ZeroVector);
            ChassisCollider->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        }
        Chassis->SetCollisionProfileName(TEXT("PhysicsActor"));
        Chassis->BodyInstance.UpdateMassProperties();
    }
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
    if (!bParticipantCar)
    {
        SetMenuSlateNavigationSuppressed(false);
        SetDrivePauseWorldState(false);
        PauseMenu.Close();
        DestroyGridParticipants();
    }
    StopGamepadHaptics();
    if (WheelDevice) { WheelDevice->Shutdown(); WheelDevice.Reset(); }
#if WITH_DEV_AUTOMATION_TESTS
    if (Replay) Replay->Stop();
#endif
    if (ContactSim) ContactSim->Stop();
    if (Body && !Body->IsActorBeingDestroyed()) { Body->Destroy(); Body = nullptr; }
    if (MenuStage) { MenuStage->Destroy(); MenuStage = nullptr; }
    FWorldDelegates::OnWorldPostActorTick.RemoveAll(this);
    ManualLog.File.Reset();
    Super::EndPlay(Reason);
}

void ATourDriver::ExitAutoDrive(const TCHAR* Source)
{
    if (!bAutoDrive || GIsEditor || GetWorld()->WorldType != EWorldType::Game || IsEngineExitRequested()) return;
    if (Telemetry)
    {
        Telemetry->Close();
        Telemetry.Reset();
    }
    UE_LOG(LogTemp, Display, TEXT("TOUR AI exit via %s, completed laps=%d"), Source, Lap.Count);
    FPlatformMisc::RequestExit(false);
}

void ATourDriver::ReturnToGrid()
{
    if (bStraightTest)
    {
        UE_LOG(LogTemp, Error, TEXT("TOUR STRAIGHT FAIL unexpected reset"));
        FPlatformMisc::RequestExitWithStatus(false, 1);
        return;
    }
    if (ManualLog.File)
    {
        ++ManualLog.Resets;
        RecordManual(TEXT("reset"));
    }
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    const bool bMultiReset = (bParticipantCar || IsMultiCarSession()) && !bStraight && Route.Length > 0.;
    if (bMultiReset)
    {
        const FTransform SlotTx = TourRace::ComputeGridTransform(Route, ActiveGridSlot, TourModeInternal::GridOrigin.Z);
        SetActorLocationAndRotation(SlotTx.GetLocation(), SlotTx.GetRotation().Rotator(), false, nullptr, ETeleportType::TeleportPhysics);
    }
    else
    {
        const FTransform StartTx = (IsValid(Circuit) && !bStraight)
            ? Circuit->GetStartGridTransform(51.0)
            : FTransform(TourModeInternal::GridOrigin);
        SetActorLocationAndRotation(StartTx.GetLocation(), StartTx.GetRotation().Rotator(), false, nullptr, ETeleportType::TeleportPhysics);
    }
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    Battery = {};
    Powertrain = {};
    ApplyPhysicsSettings(false);
    AutoBrakeAidPedal = 0.;
    AutoBrakeAssistState = {};
    LastCueBrakeEnv = TourBrakePlanner::FBrakeEnvelope::GT3Race();
    if (ContactSim) ContactSim->Invalidate();
    for (float& S : Spin) S = 0.f;
    Steer = 0;
    ManualDriverSteerDeg = 0.f;
    CountersteerAssistState.Reset();
    ThrottleInput = BrakeInput = SteeringInput = 0;
    Speed = 0.;
    LastProgress = StalledSeconds = 0;
    bRunning = false;
    bRecovering = false;
    bWrongWay = false;
    if (bMultiReset) Lap.ResetGridSlot(ActiveGridSlot.StationOffsetM * 100., Route.Length);
    else Lap.ResetRun();
    TrackLimits.Reset();
    Chase.Reset();
    Cue = {};
    Instruments.ResetRun();
    LastSoundFrame = {};
    LastSoundFrame.Profile = TourSound::ToAudioVehicleProfile(Vehicle().AudioProfile);
    LastSoundFrame.RedlineRpm = Instruments.DisplayRedline;
    LastSoundFrame.Rpm = Instruments.Rpm;
    LastAudioRivalIndices.Reset();
    LastImpactAudioTime = -10.;
    LastGlobalImpactAudioTime = -10.;
    LastGlobalImpactIntensity = 0.f;
    if (DriveSound) DriveSound->ResetDrive();
    if (Body) Body->GetRootComponent()->SetRelativeLocationAndRotation(FVector::ZeroVector, FRotator::ZeroRotator);
    RacecraftMemory = {};
    CurrentRacecraftState = TourRace::ERacecraftState::FreeAir;
    PreviousSlip = 0.;
    if (Racer) Racer->ResetForStandingStart();
    if (!bParticipantCar)
        StartSequence.Reset(bStartSequenceEnabled);
    if (!bParticipantCar && IsMultiCarSession())
    {
        for (int32 I = 1; I < RaceCars.Num(); ++I)
            if (ATourDriver* Car = RaceCars[I].Get())
                Car->ReturnToGrid();
        UpdateRaceSession(1.f / 60.f);
    }
}

void ATourDriver::Tick(float Dt)
{
    Super::Tick(Dt);
    if (bParticipantCar)
    {
        if (GetWorld() && GetWorld()->IsPaused()) return;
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
    APlayerController* PC = Cast<APlayerController>(GetController());
    if (!PC || !Body || Dt <= 0.f) return;

    const bool Live = IsManualDrive();
    bool bMenuBlocking = false;
    if (!HandleDriveSessionInput(PC, Dt, Live, bMenuBlocking)) return;

    Time += Dt;
    const TourStart::FStartSequenceEvent StartEv = StartSequence.Advance(Dt, bMenuBlocking);
    if (StartEv.Kind != TourStart::EStartEventKind::None)
        OnStartSequenceEvent(StartEv);
    if (RaceCars.Num() > 1) UpdateRaceSession(Dt);
    if (SettingsStatusUntil > 0.f && SettingsInputClock > double(SettingsStatusUntil))
    {
        SettingsStatus.Reset();
        SettingsStatusUntil = 0.f;
    }

    bool bReference = false, bKerbGrassPhotos = false, bCircuitPhotos = false;
    if (TickCaptureAndPhotoHooks(PC, Dt, bReference, bKerbGrassPhotos, bCircuitPhotos)) return;

    StepPrimaryVehicleDrive(PC, Dt, Live, bMenuBlocking, bReference, bKerbGrassPhotos, bCircuitPhotos);
}
