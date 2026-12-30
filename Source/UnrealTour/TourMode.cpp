#include "TourMode.h"
#include "Mode/TourModeInternal.h"
#include "HUD/TourHudViewContracts.h"
#include "Audio/TourAudioComponent.h"
#include "Menu/TourMenuStage.h"
#include "Menu/TourMenuUI.h"
#include "Rendering/TourLookDev.h"
#include "Rendering/TourWeatherSubsystem.h"
#include "Track/CircuitCollisions.h"
#include "Track/TourTrack.h"
#include "Vehicle/TourCarBody.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "Vehicle/Physics/TourAero.h"
#include "Vehicle/Physics/TourCollisionModel.h"
#include "Vehicle/Physics/TourContactSim.h"
#include "Camera/CameraComponent.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/BoxComponent.h"
#include "Components/DecalComponent.h"
#include "Components/DirectionalLightComponent.h"
#include "Components/SkyLightComponent.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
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

namespace
{
    bool ShouldBootIntoMenu(UWorld* World, const TCHAR* CmdLine)
    {
        if (GIsEditor || !World || World->WorldType != EWorldType::Game) return false;
        if (!FParse::Param(CmdLine, TEXT("TourMenu")) || FParse::Param(CmdLine, TEXT("TourDirect"))) return false;
        int32 Laps = 0;
        const bool bAutomation = FParse::Param(CmdLine, TEXT("TourSmoke")) || FParse::Param(CmdLine, TEXT("TourProbe"))
            || FParse::Param(CmdLine, TEXT("TourLapTest")) || FParse::Param(CmdLine, TEXT("TourPhoto"))
            || FParse::Param(CmdLine, TEXT("TourStraightTest")) || FParse::Param(CmdLine, TEXT("TourSequence"))
            || FParse::Param(CmdLine, TEXT("TourLookShots")) || FParse::Param(CmdLine, TEXT("TourMeasure"))
            || FParse::Param(CmdLine, TEXT("TourGroundCheck")) || FParse::Param(CmdLine, TEXT("TourC4Replay"))
            || FParse::Param(CmdLine, TEXT("TourKestrel")) || FParse::Param(CmdLine, TEXT("TourSettingsShot"))
            || (FParse::Value(CmdLine, TEXT("TourAILaps="), Laps) && Laps > 0);
        return !bAutomation;
    }

    TourTrackRegistry::ETourCircuitId ResolveStartupTrackId(UWorld* World, const TCHAR* CmdLine, bool bMenuBoot)
    {
        // Explicit CLI -TourTrack= / -Track= always takes top precedence.
        FString CliTrack;
        if (!FParse::Value(CmdLine, TEXT("TourTrack="), CliTrack) || CliTrack.IsEmpty())
            FParse::Value(CmdLine, TEXT("Track="), CliTrack);
        if (!CliTrack.IsEmpty())
        {
            if (const TourTrackRegistry::FTourTrackDescriptor* Found = TourTrackRegistry::Find(CliTrack))
                return Found->CircuitId;
        }

        const TourSettings::FCliOverrides CliOv = TourSettings::ParseCommandLine(CmdLine);
        if (CliOv.bIgnoreUserSettings && !bMenuBoot)
        {
            return TourTrackRegistry::SelectedFromCommandLine().CircuitId;
        }

        // Respect saved MainMenu.ini / UserSettings.ini SelectedTrack so booting directly or
        // into Menu with Spa selected never wastes 2-4 s building Silverstone first.
        TourMenu::FMenuState StartupMenu;
        const TourMenu::FConfigValues Defaults = TourMenu::ReadConfigFile(TourMenu::DefaultMenuConfigPath());
        TourMenu::FConfigValues User;
        if (!CliOv.bIgnoreUserSettings)
        {
            User = TourMenu::ReadConfigFile(TourMenu::UserMenuConfigPath());
            if (User.Track.IsEmpty())
            {
                TourSettings::FTourSettings SavedSettings;
                TourSettings::ResetToDefaults(SavedSettings);
                if (TourSettings::LoadFromFile(SavedSettings, TourSettings::ResolveConfigPath(CmdLine))
                    && !SavedSettings.SelectedTrack.IsEmpty())
                {
                    User.Track = SavedSettings.SelectedTrack;
                }
            }
        }
        const TourMenu::FConfigValues Cli = TourMenu::CliConfig();
        TourMenu::ResolveConfig(StartupMenu, Defaults, User, Cli);
        return TourMenu::GetTrack(StartupMenu).CircuitId;
    }
}

ATourMode::ATourMode()
{
    DefaultPawnClass = ATourDriver::StaticClass();
    HUDClass = ATourDisplay::StaticClass();
}

void ATourMode::InitGame(const FString& Map, const FString& Options, FString& Error)
{
    Super::InitGame(Map, Options, Error);
    const TCHAR* CmdLine = FCommandLine::Get();
    const bool bMenuBoot = ShouldBootIntoMenu(GetWorld(), CmdLine);
    const TourTrackRegistry::ETourCircuitId SelectedId = ResolveStartupTrackId(GetWorld(), CmdLine, bMenuBoot);
    if (ATourTrack* Track = GetWorld()->SpawnActorDeferred<ATourTrack>(ATourTrack::StaticClass(), FTransform::Identity))
    {
        Track->SetTrackId(SelectedId);
        // When booting into the Showroom HOME menu, defer heavy track geometry construction
        // until P2 background pre-warm, CIRCUIT tab, or START GAME (keeps world atmosphere live
        // in <2 ms while cutting wasted boot Silverstone build latency to 0 ms!).
        if (bMenuBoot)
        {
            Track->SetDeferGeometryBuild(true);
        }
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
    Chassis->BodyInstance.SetMaxDepenetrationVelocity(TourCollisionModel::CarMaxDepenetrationVelCmS);
    // Wave 1B: Welded 16-vertex boat-tapered chamfered convex hull (all 3 vehicles),
    // configured with bContributeToMass=false inside ConfigureChassisCollider().
    ChassisCollider = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("ChassisCollider"));
    ChassisCollider->SetupAttachment(Chassis);
    ChassisCollider->SetSimulatePhysics(false);
    ChassisCollider->bUseComplexAsSimpleCollision = false;
    ChassisCollider->bUseAsyncCooking = false;
    ChassisCollider->SetHiddenInGame(true);
    ChassisCollider->SetVisibility(false, false);
    ChassisCollider->SetCastShadow(false);
    ChassisCollider->SetGenerateOverlapEvents(false);
    ChassisCollider->SetCanEverAffectNavigation(false);
    ChassisCollider->BodyInstance.bAutoWeld = true;
    ChassisCollider->BodyInstance.SetMaxDepenetrationVelocity(TourCollisionModel::CarMaxDepenetrationVelCmS);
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
    // Apply unified atmosphere/weather/tire CLI overrides directly so direct boots, offscreen captures,
    // and menu-driven starts share the exact single-source parser in TourAtmosphereTypes.h.
    {
        const TourAtmosphere::FTourAtmosphereCliOverrides AtmosCli = TourAtmosphere::ParseAtmosphereCliOverrides(CmdLine);
        if (AtmosCli.bHasTimeOfDay)
        {
            Menu.TimeOfDaySetting = AtmosCli.TimeOfDay;
        }
        if (AtmosCli.bHasWeather)
        {
            Menu.Weather = AtmosCli.Weather;
        }
        SessionTireCompoundSetting = AtmosCli.bHasTireCompound
            ? AtmosCli.TireCompound
            : TourAtmosphere::ETourTireCompoundSetting::Auto;
        SessionWeatherRate = AtmosCli.bHasWeatherRate
            ? AtmosCli.WeatherRate
            : TourAtmosphere::ETourWeatherRate::Auto;
        SessionWeatherSeed = AtmosCli.bHasWeatherSeed
            ? AtmosCli.WeatherSeed
            : TourAtmosphere::DefaultWeatherSeed;
    }
    Settings.SelectedTrack = TourMenu::GetTrack(Menu).Id;
    Settings.SessionLapCount = Menu.LapCount;
    if (bWantMenu)
    {
        ApplyRuntimeSettings(true, nullptr);
        ApplyActiveAtmosphere();
        EnterMenu();
        return;
    }
    InitDrive();
}

TourTrackRegistry::ETourCircuitId ATourDriver::ActiveTrackId() const
{
    return IsValid(Circuit) ? Circuit->GetTrackId() : TourTrackRegistry::ETourCircuitId::SilverstoneGP;
}

void ATourDriver::UpdateInstrumentsWeatherSnapshot()
{
    const ETourResolvedWeatherState InitialState =
        TourAtmosphere::ResolveInitialWeatherState(ActiveAtmosphere.Weather, SessionWeatherSeed);
    ActiveTireCompound = TourAtmosphere::ResolveStartingTireCompound(
        SessionTireCompoundSetting, ActiveAtmosphere.Weather, InitialState);

    FTourWeatherRuntimeTelemetry& Wx = Instruments.Weather;
    Wx.SelectedPreset = ActiveAtmosphere.Weather;
    Wx.CurrentState = InitialState;
    Wx.ForecastState = InitialState;
    Wx.Trend = ETourWeatherTrend::Steady;
    Wx.ActiveCompound = ActiveTireCompound;
    Wx.bDynamicActive = TourAtmosphere::IsDynamicWeatherPreset(ActiveAtmosphere.Weather);

    switch (InitialState)
    {
        case ETourResolvedWeatherState::LightRain:
            Wx.RainIntensity = 0.35f;
            Wx.TrackWetness  = 0.55f;
            Wx.WaterDepthMm  = 0.80f;
            Wx.AmbientTempC  = 17.f;
            Wx.TrackTempC    = 19.f;
            break;
        case ETourResolvedWeatherState::HeavyRain:
            Wx.RainIntensity = 1.00f;
            Wx.TrackWetness  = 0.92f;
            Wx.WaterDepthMm  = 2.60f;
            Wx.AmbientTempC  = 15.f;
            Wx.TrackTempC    = 16.f;
            break;
        case ETourResolvedWeatherState::Overcast:
            Wx.RainIntensity = 0.f;
            Wx.TrackWetness  = 0.f;
            Wx.WaterDepthMm  = 0.f;
            Wx.AmbientTempC  = 20.f;
            Wx.TrackTempC    = 26.f;
            break;
        case ETourResolvedWeatherState::Cloudy:
            Wx.RainIntensity = 0.f;
            Wx.TrackWetness  = 0.f;
            Wx.WaterDepthMm  = 0.f;
            Wx.AmbientTempC  = 22.f;
            Wx.TrackTempC    = 31.f;
            break;
        case ETourResolvedWeatherState::Clear:
        default:
            Wx.RainIntensity = 0.f;
            Wx.TrackWetness  = 0.f;
            Wx.WaterDepthMm  = 0.f;
            Wx.AmbientTempC  = 25.f;
            Wx.TrackTempC    = 35.f;
            break;
    }

    if (ActiveAtmosphere.Weather == ETourWeather::DryToRain)
    {
        Wx.ForecastState = ETourResolvedWeatherState::LightRain;
        Wx.Trend = ETourWeatherTrend::Worsening;
    }
    else if (ActiveAtmosphere.Weather == ETourWeather::RainToDry)
    {
        Wx.ForecastState = ETourResolvedWeatherState::Clear;
        Wx.Trend = ETourWeatherTrend::Clearing;
    }

    const ETourTrackWetnessTier Tier = TourAtmosphere::ClassifyTrackWetness(Wx.TrackWetness, Wx.WaterDepthMm);
    Wx.bCompoundMismatch =
        (Wx.ActiveCompound == ETourTireCompound::Slick && (Tier == ETourTrackWetnessTier::Wet || Tier == ETourTrackWetnessTier::Soaked))
        || (Wx.ActiveCompound == ETourTireCompound::Wet && Tier == ETourTrackWetnessTier::Dry && !Wx.bDynamicActive);
    const TourTrackRegistry::FTourTrackDescriptor& TrackDesc = TourTrackRegistry::ById(ActiveTrackId());
    Wx.AltitudeM = float(TrackDesc.AltitudeM);
    Wx.AirDensityKgM3 = float(TourAero::ComputeIsaAirDensityKgM3(
        TrackDesc.AltitudeM, TourAero::AtmosphereConstants::SeaLevelTempC));
    if (const UWorld* WxWorld = GetWorld())
    {
        if (const UTourWeatherSubsystem* WxSub = WxWorld->GetSubsystem<UTourWeatherSubsystem>())
        {
            const TourWeather::FTourWeatherVisualState& WxVis = WxSub->GetVisualState();
            Wx.WindWorldMps = FVector2f(WxVis.WindVelocityMps.X, WxVis.WindVelocityMps.Y);
            Wx.WindSpeedMps = Wx.WindWorldMps.Size();
            Wx.WindGustAlpha = FMath::Clamp(WxVis.WindGustAlpha, 0.f, 1.f);
        }
    }
    Wx.bValid = true;
}

void ATourDriver::ApplyActiveAtmosphere()
{
    ActiveAtmosphere = TourAtmosphere::ResolveAtmosphereNow({ Menu.TimeOfDaySetting, Menu.Weather });
    if (ActiveAtmosphere.bResolvedFromAuto)
    {
        Menu.ResolvedAutoTimeOfDay = ActiveAtmosphere.TimeOfDay;
    }
    UpdateInstrumentsWeatherSnapshot();

    const TourTrackRegistry::ETourCircuitId CircuitId = ActiveTrackId();
    UWorld* World = GetWorld();
    const bool bCloudsVisible = Settings.bClouds;
    const bool bInShowroom = bMenu && (MenuPage != TourMenu::EPage::Track);
    const bool bInCircuitShowcase = bMenu && (MenuPage == TourMenu::EPage::Track);
    const bool bHighAltitudeOverview = bInCircuitShowcase && (Menu.MapView == TourMenu::EMapView::TopDown);

    if (World)
    {
        FTourLookDev::ApplyTrackAtmosphere(World, CircuitId, ActiveAtmosphere, bCloudsVisible);

        if (bInCircuitShowcase)
        {
            FTourLookDev::SetCircuitShowcaseAtmosphere(World, true, bHighAltitudeOverview);
        }
        else if (bInShowroom)
        {
            // Showroom cloud-shadow guard: keep Sun->bCastCloudShadows = false and
            // SkyLight->bCloudAmbientOcclusion = false while inside the covered Showroom.
            for (TActorIterator<AActor> It(World); It; ++It)
            {
                AActor* Actor = *It;
                if (!Actor) continue;
                if (UDirectionalLightComponent* Sun = Actor->FindComponentByClass<UDirectionalLightComponent>())
                {
                    if (Sun->bCastCloudShadows)
                    {
                        Sun->bCastCloudShadows = false;
                        Sun->MarkRenderStateDirty();
                    }
                }
                if (USkyLightComponent* SkyLight = Actor->FindComponentByClass<USkyLightComponent>())
                {
                    if (SkyLight->bCloudAmbientOcclusion)
                    {
                        SkyLight->bCloudAmbientOcclusion = false;
                        SkyLight->MarkRenderStateDirty();
                    }
                }
            }
        }
    }

    if (Camera)
    {
        const TourLookDev::EPostProcessContext Context = bInShowroom
            ? TourLookDev::EPostProcessContext::Showroom
            : (bInCircuitShowcase ? TourLookDev::EPostProcessContext::CircuitShowcase : TourLookDev::EPostProcessContext::OnTrack);
        FTourLookDev::ApplyAtmospherePostProcess(
            Camera->PostProcessSettings, Context, ActiveAtmosphere, CircuitId, bCloudsVisible);
    }

    UE_LOG(LogTemp, Display,
        TEXT("TOUR atmosphere track=%s setting=%s resolved=%s weather=%s autoDet=%d hour=%d clouds=%d"),
        *TourTrackRegistry::ById(CircuitId).TrackId.ToString(),
        TourAtmosphere::TimeOfDaySettingId(Menu.TimeOfDaySetting),
        TourAtmosphere::ResolvedTimeOfDayId(ActiveAtmosphere.TimeOfDay),
        TourAtmosphere::WeatherId(ActiveAtmosphere.Weather),
        ActiveAtmosphere.bDeterministicFallback ? 1 : 0,
        ActiveAtmosphere.LocalHourUsed,
        bCloudsVisible ? 1 : 0);
}

bool ATourDriver::EnsureActiveTrack(TourTrackRegistry::ETourCircuitId TargetId)
{
    if (IsValid(Circuit) && Circuit->GetTrackId() == TargetId)
    {
        Circuit->EnsureGeometryBuilt();
        return true;
    }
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
    ApplyActiveAtmosphere();
    if (bMenu)
    {
        Circuit->ResetStartLights();
        Circuit->SetTrackRenderingVisible(MenuPage == TourMenu::EPage::Track);
        MenuTrackShowcaseState.Reset();
        MenuTrackOverviewAtmosphereState.Reset();
    }
    UE_LOG(LogTemp, Display, TEXT("TOUR active track swapped to %s"),
        *TourTrackRegistry::ById(TargetId).TrackId.ToString());
    return true;
}

void ATourDriver::InitDrive()
{
    const double InitDriveStartS = FPlatformTime::Seconds();
    // Reset per-session state so a menu-driven start (including after returning
    // to the menu with M) is identical to the original BeginPlay path.
    FinalizeOfflineCapture();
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
    PhysicsDebugState.Reset();
#if WITH_DEV_AUTOMATION_TESTS
    if (!GIsEditor && FParse::Param(FCommandLine::Get(), TEXT("TourPhysicsDebugOpen")))
    {
        PhysicsDebugState.bOpen = true;
        PhysicsDebugState.bCompact = FParse::Param(FCommandLine::Get(), TEXT("TourPhysicsDebugCompact"));
    }
#endif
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
    AiRecoveryState.Reset();
    ResetTrackRecoveryPrompt();
    bTest = bLapTest = bPhoto = bProbe = bStraightTest = false;
    Time = 0.;
    AutoLapGoal = 0; SpeedCap = 173; Collisions = 0;
    CarContacts = 0; SevereCarCollisions = 0; LastCarContactTime = -10.;
    LostContactFrames = 0; MaxDeviation = 0.; MaxDrift = 0.;
    PeakSpeed = PeakYaw = 0.; BrakeStation = -1.;
    MinDt = 1.; MaxDt = 0.; Ticks = 0;
    PeakThrottle = PeakBrake = Leftmost = Rightmost = 0.f;
    LastProgress = StalledSeconds = 0.;
    LastRoadEdge = INDEX_NONE;
    FocusCarIndex = 0;
    bTvBroadcastCamera = false;
    bPendingTvForceCutNextRig = false;
    TvLosCheckAccumS = 0.0;
    bTvLastLosOccluded = false;
    TvAudioCutEnvelopeTimerS = 0.0;
    LastKerb = 0.;
    LastSoundFrame = {};
    LastAudioFocusCarIndex = 0;
    LastAudioRpm = 950.;
    LastAudioRivalIndices.Reset();
    LastImpactAudioTime = -10.;
    LastGlobalImpactAudioTime = -10.;
    LastGlobalImpactIntensity = 0.f;
    bMultiCarFinished = false;
    ActiveLapGoal = 0;
    bFinalLapTriggered = false;
    FinalLapBannerRemainingS = 0.0;
    RaceFinishPhase = TourRace::ERaceFinishPhase::Racing;
    CheckeredBannerElapsedS = 0.0;
    CheckeredBannerRank = 1;
    FinalResults.Reset();
    RaceResultsFocusIndex = 0;
    RaceResultsGamepadNav.Reset();
    PrevStewardPos2D = FVector2D::ZeroVector;
    bHasPrevStewardPos2D = false;
    bCarFinishedRace = false;
    CarRawFinishTimeS = 0.0;
    StartSequence.SkipImmediate();
    bStartSequenceEnabled = false;
    LiveCircuitSignalState.Reset();
    LiveCircuitSignals = {};
    RacecraftMemory = {};
    CurrentRacecraftState = TourRace::ERacecraftState::FreeAir;
    RaceStats.Reset();
    Standings.Reset();
    LeaderTimingHistory.Reset();
    RaceAwarenessTracker.Reset();
    FastestLapToast.Reset();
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

    // Single-car automation/smoke/straight/AI-lap modes force Qualifying (0 AI) unless
    // multi-car Race/Spectate was explicitly requested on the CLI, preserving all CI gates.
    int32 CliAiLaps = 0;
    FParse::Value(CmdLine, TEXT("TourAILaps="), CliAiLaps);
    FString CliRaceModeStr;
    const bool bHasExplicitRaceMode = FParse::Value(CmdLine, TEXT("TourRaceMode="), CliRaceModeStr) && !CliRaceModeStr.IsEmpty();
    const bool bHasExplicitSpectate = FParse::Param(CmdLine, TEXT("TourSpectate"));
    int32 CliAiCountVal = -1;
    const bool bHasExplicitAiCount = FParse::Value(CmdLine, TEXT("TourAICount="), CliAiCountVal);
    const bool bExplicitMultiCarCli = bHasExplicitSpectate || bHasExplicitAiCount
        || (bHasExplicitRaceMode && (CliRaceModeStr.Equals(TEXT("race"), ESearchCase::IgnoreCase)
            || CliRaceModeStr.Equals(TEXT("vsai"), ESearchCase::IgnoreCase)
            || CliRaceModeStr.Equals(TEXT("spectate"), ESearchCase::IgnoreCase)
            || CliRaceModeStr.Equals(TEXT("spectator"), ESearchCase::IgnoreCase)
            || CliRaceModeStr.Equals(TEXT("aionly"), ESearchCase::IgnoreCase)));
    const bool bSingleCarAiCli = !bExplicitMultiCarCli && (FParse::Param(CmdLine, TEXT("TourAI")) || CliAiLaps > 0);
    const bool bSingleCarAutomation = bTest || bProbe || bLapTest || bPhoto || bStraight || bStraightTest
        || FParse::Param(CmdLine, TEXT("TourManualReplay")) || FParse::Param(CmdLine, TEXT("TourGroundCheck"))
        || FParse::Param(CmdLine, TEXT("TourC4Replay")) || bSingleCarAiCli;
    TourMenu::FMenuState SessionMenu = Menu;
    if (bSingleCarAutomation)
    {
        TourMenu::SetRaceMode(SessionMenu, TourMenu::ERaceMode::Qualifying);
        TourMenu::SetAICount(SessionMenu, 0);
    }
    ActiveRaceMode = SessionMenu.RaceMode;
    TrackLimitSteward.Reset(IsRaceCountingMode()
        ? TourRaceRules::EStewardRuleSet::RaceFiaA1
        : TourRaceRules::EStewardRuleSet::Qualifying);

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
    const bool bTrackAlreadyWarm = IsValid(Circuit) && Circuit->GetTrackId() == TargetTrackId && Circuit->IsGeometryBuilt();
    const double TrackStartS = FPlatformTime::Seconds();
    EnsureActiveTrack(TargetTrackId);
    const double TrackMs = (FPlatformTime::Seconds() - TrackStartS) * 1000.0;
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> ActiveSurvey =
        IsValid(Circuit) ? Circuit->GetSurvey() : TourTrackRegistry::GetSurvey(TargetTrackId);
    const TourTrackRegistry::FTourTrackDescriptor& ActiveDesc = TourTrackRegistry::ById(TargetTrackId);
    Route.InitFromSurvey(ActiveSurvey);
    Instruments.ConfigureSectorFractions(ActiveDesc.SectorFractions[0], ActiveDesc.SectorFractions[1]);

    FString CliGridSpec;
    FParse::Value(CmdLine, TEXT("TourGridCars="), CliGridSpec, false);
    const TArray<TourRace::FGridSlotSpec> GridSpec = TourRace::BuildGrid(SessionMenu, CliGridSpec, &ActiveSurvey.Get(), &Settings);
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
            TourVehicleRegistry::FVehiclePaintDescriptor Desc;
            Desc.Id = *Paint->Id;
            Desc.Name = *Paint->Name;
            Desc.NameZh = *Paint->NameZh;
            Desc.Kind = Paint->Kind;
            Desc.Color = Paint->Color;
            Desc.AccentColor = Paint->AccentColor;
            Desc.Metallic = Paint->Metallic;
            Desc.Roughness = Paint->Roughness;
            Desc.Coat = Paint->Coat;
            Desc.CoatRoughness = Paint->CoatRoughness;
            Desc.FlakeStrength = Paint->FlakeStrength;
            Desc.bShowStripe = Paint->bShowStripe;
            Desc.bUniqueOnGrid = Paint->bUniqueOnGrid;
            Desc.HueBucket = Paint->HueBucket;
            Desc.BodyBaseColorPath = Paint->BodyBaseColorPath.IsEmpty() ? nullptr : *Paint->BodyBaseColorPath;
            Desc.GlassBaseColorPath = Paint->GlassBaseColorPath.IsEmpty() ? nullptr : *Paint->GlassBaseColorPath;
            Desc.CaliperColor = Paint->CaliperColor;
            Body->SetPaintVariant(Desc);
            DriverIdentity.AccentColor = Paint->Color;
        }
    }
    const bool bLegacy = FParse::Param(CmdLine, TEXT("TourLegacy"));
    bUltra = Body && (bGT3 || (!Body->IsKestrel() && !bLegacy));
    Instruments.VehicleId = CarSpec.Model;
    Instruments.DisplayRedline = CarSpec.RedlineRpm;
    ConfigureChassisCollider(CarSpec);
    Powertrain = {};
    ApplyRuntimeSettings(true, nullptr);
    if (!bStraight)
    {
        const TourSettings::ETourDamageMode SessionDmgMode =
            (bParticipantCar || IsSpectatorSession()) && Settings.DamageMode == TourSettings::ETourDamageMode::Realistic
            ? TourSettings::ETourDamageMode::Light
            : Settings.DamageMode;
        TireState.DamageState.SetMode(static_cast<TourDamage::EDamageMode>(SessionDmgMode));
    }
    if (bGT3 && !bStraight)
    {
        TireState.ApplyCircuitAeroAndBrakeDuct(ActiveDesc.DefaultAeroTrim, ActiveDesc.DefaultBrakeDuctOpening);
        TireState.AeroAirDensityKgM3 = TourAero::ComputeIsaAirDensityKgM3(
            ActiveDesc.AltitudeM, TourAero::AtmosphereConstants::SeaLevelTempC);
    }
    TourMfd::InitFromVehicleState(MfdState, TireState, Settings);
    TourMfd::BuildTelemetry(MfdState, TireState, Instruments.Mfd);
    ApplyActiveAtmosphere();
    Chassis->SetMassOverrideInKg(NAME_None, bUltra ? TireState.Profile.MassKg : TourModeInternal::LegacyCarMassKg);
    if (bUltra)
    {
        Chassis->SetLinearDamping(0.f);
        UE_LOG(LogTemp, Display, TEXT("TOUR grip scale %.3f"), GripScale);
    }
    // Follow the visual shell's heave and roll, including the static mesh path.
    if (auto* Shadow = FTourLookDev::AttachCarGroundingShadow(Body.Get()))
    {
        FTourLookDev::ApplyCarGroundingFootprint(Shadow, Body->Vehicle().ContactFootprint);
    }
    const double TilesAndPlanStartS = FPlatformTime::Seconds();
    const bool bTilesAlreadyCached = IsValid(Circuit) && Circuit->GetCachedTiles().IsValid();
    RebuildSharedBrakePlan();
    if (bUltra && !bStraight && Circuit) ContactSim = MakeShared<FTourContactSim>(*this);
    const double TilesAndPlanMs = (FPlatformTime::Seconds() - TilesAndPlanStartS) * 1000.0;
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
        const bool bQualiSolo = (ActiveRaceMode == TourMenu::ERaceMode::Qualifying && TourMenu::EffectiveAICount(SessionMenu) == 0);
        bAutoDrive = bSpectateMode || (bQualiSolo && (FParse::Param(CmdLine, TEXT("TourAI")) || AutoLapGoal > 0));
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
                Racer.Emplace();
                Racer->SetSimAtlasEnabled(!FParse::Param(CmdLine, TEXT("TourLegacyAI")));
                Racer->Plan(Route, Car, SpeedCap, Diff, DriverIdentity.Personality, &DriverIdentity.DriverDNA);
                Racer->SetDriverCarIndex(DriverIdentity.CarIndex);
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

    if (AutoLapGoal > 0)
    {
        ActiveLapGoal = AutoLapGoal;
    }
    else if (!bSingleCarAutomation && !bStraight && TourMenu::UsesFiniteLaps(ActiveRaceMode))
    {
        ActiveLapGoal = TourMenu::EffectiveLapCount(SessionMenu);
    }
    else
    {
        ActiveLapGoal = 0;
    }

    const double GridStartS = FPlatformTime::Seconds();
    RaceCars.Add(this);
    CarIdentities.Add(DriverIdentity);
    if (GridSpec.Num() > 1 && !bStraight)
    {
        Chassis->SetNotifyRigidBodyCollision(true);
        SpawnGridParticipants(GridSpec);
    }
    const double GridMs = (FPlatformTime::Seconds() - GridStartS) * 1000.0;
    const double InitDriveTotalMs = (FPlatformTime::Seconds() - InitDriveStartS) * 1000.0;

    // P1-03: Instant green release for Qualifying (both 0 AI and 1 AI — AI 1 uses staggered 4.0 s / 120 m release
    // instead of 5-red-light side-by-side T1 racing!) unless -TourForceStartCountdown is explicitly passed.
    // Keep 5-red-lights standing start for Race and Spectate.
    const bool bQualifyingInstantGreen =
        (ActiveRaceMode == TourMenu::ERaceMode::Qualifying)
        && !FParse::Param(CmdLine, TEXT("TourForceStartCountdown"));
    bStartSequenceEnabled = !bQualifyingInstantGreen && TourStart::ShouldEnableFromCommandLine(
        CmdLine, GIsEditor, bTest, bProbe, bLapTest, bPhoto, bStraight, bStraightTest, AutoLapGoal);
    StartSequence.Reset(bStartSequenceEnabled);
    if (IsValid(Circuit))
        Circuit->SyncStartLights(StartSequence, /*bInMenuShowcase=*/false, /*bAllowInstantGreenPulse=*/!bStraight);
    UpdateLiveCircuitSignals(0.f);

    // Configure Spectate Broadcast TV Director (Wave 1 + Wave 2):
    // Spectate defaults to TV Broadcast with Auto-Battle Director OFF (opt-in via B / Gamepad X or -TourTvAutoBattle)
    // so Wave 1 deterministic manual-focus behavior stays intact unless enabled.
    TvDirector.ConfigureForCircuit(TargetTrackId, ActiveSurvey);
    if (IsSpectatorSession() && !bStraight && !bPhoto && !bTest && !bProbe && !bLapTest)
    {
        bTvBroadcastCamera = !FParse::Param(CmdLine, TEXT("TourNoTvCam"));
        if (FParse::Param(CmdLine, TEXT("TourTvCam")))
        {
            bTvBroadcastCamera = true;
        }
        FString CameraViewArg;
        if (FParse::Value(CmdLine, TEXT("TourCameraView="), CameraViewArg, false))
        {
            const FString LowerCam = CameraViewArg.TrimStartAndEnd().ToLower();
            if (LowerCam == TEXT("hood"))
            {
                Chase.View = FTourChaseCamera::EView::Hood;
                bTvBroadcastCamera = false;
            }
            else if (LowerCam == TEXT("far"))
            {
                Chase.View = FTourChaseCamera::EView::Far;
                bTvBroadcastCamera = false;
            }
            else if (LowerCam == TEXT("close"))
            {
                Chase.View = FTourChaseCamera::EView::Close;
                bTvBroadcastCamera = false;
            }
            else if (LowerCam == TEXT("roof") || LowerCam == TEXT("tcam") || LowerCam == TEXT("t-cam") || LowerCam == TEXT("roofpod"))
            {
                Chase.View = FTourChaseCamera::EView::Roof;
                bTvBroadcastCamera = false;
            }
            else if (LowerCam == TEXT("onboard") || LowerCam == TEXT("rollcage") || LowerCam == TEXT("roll-cage") || LowerCam == TEXT("cockpit"))
            {
                Chase.View = FTourChaseCamera::EView::Onboard;
                bTvBroadcastCamera = false;
            }
            else if (LowerCam == TEXT("bumper") || LowerCam == TEXT("nose"))
            {
                Chase.View = FTourChaseCamera::EView::Bumper;
                bTvBroadcastCamera = false;
            }
        }
        if (bTvBroadcastCamera && FParse::Param(CmdLine, TEXT("TourTvAutoBattle")))
        {
            TvDirector.SetAutoBattleEnabled(true);
        }
        TvDirector.OnFocusCarChanged();
    }

    UE_LOG(LogTemp, Display, TEXT("TOUR drivetrain=%s"), bUltra ? CarSpec.DriveLog : TEXT("Legacy"));
    UE_LOG(LogTemp, Display, TEXT("TOUR START TIMING track=%s cars=%d initMs=%.1f trackMs=%.1f tilesPlanMs=%.1f gridMs=%.1f trackWarm=%d tilesWarm=%d"),
        *ActiveDesc.TrackId.ToString(), RaceCars.Num(), InitDriveTotalMs, TrackMs, TilesAndPlanMs, GridMs,
        bTrackAlreadyWarm ? 1 : 0, bTilesAlreadyCached ? 1 : 0);
    UE_LOG(LogTemp, Display, TEXT("TOUR ready, body=%d mass=%.1f raceMode=%s cars=%d"),
        IsValid(Body.Get()), Chassis->GetMass(), *TourMenu::RaceModeId(ActiveRaceMode), RaceCars.Num());
    InitOfflineCapture();
}

void ATourDriver::ConfigureChassisCollider(const TourVehicleRegistry::FVehicleEntry& CarSpec)
{
    const FVector ExtentCm = !CarSpec.CollisionExtentCm.IsZero()
        ? CarSpec.CollisionExtentCm
        : TourVehicleRegistry::DefaultSU7CollisionExtentCm;
    if (!ChassisPhysMat)
    {
        ChassisPhysMat = TourTrackCollision::CreateCarChassisPhysMat(this);
    }
    // Keep Chassis centered at actor CG origin with exact vehicle extents so Chaos
    // mass/inertia and GetScaledBoxExtent() stay 100% unchanged for every subsystem.
    Chassis->SetBoxExtent(ExtentCm, false);
    Chassis->SetPhysMaterialOverride(ChassisPhysMat);
    Chassis->BodyInstance.SetMaxDepenetrationVelocity(TourCollisionModel::CarMaxDepenetrationVelCmS);
    Chassis->BodyInstance.InertiaTensorScale =
        TourVehicle::FSuspensionSpec::ForVehicle(CarSpec.Model).InertiaTensorScale;
    if (ChassisCollider)
    {
        // Mass-only carrier on Chassis at (0,0,0): exact CG & diagonal box inertia,
        // zero collision contacts on the sharp rectangular mass box.
        Chassis->SetCollisionEnabled(ECollisionEnabled::PhysicsOnly);
        Chassis->SetCollisionResponseToAllChannels(ECR_Ignore);
        // Welded 16-vertex boat-tapered chamfered convex hull in CG-local cm (all 3 cars):
        // bContributeToMass=false keeps COM, mass & diagonal box inertia 100% anchored on Chassis.
        Chassis->BodyInstance.UnWeld(&ChassisCollider->BodyInstance);
        ChassisCollider->SetRelativeLocation(FVector::ZeroVector);
        ChassisCollider->SetRelativeRotation(FRotator::ZeroRotator);
        ChassisCollider->bUseComplexAsSimpleCollision = false;
        ChassisCollider->bUseAsyncCooking = false;
        ChassisCollider->SetHiddenInGame(true);
        ChassisCollider->SetVisibility(false, false);
        ChassisCollider->SetCastShadow(false);
        ChassisCollider->SetPhysMaterialOverride(ChassisPhysMat);

        TArray<TArray<FVector>> ConvexMeshes;
        ConvexMeshes.Add(TourCollisionModel::BuildChamferedHullVertices(CarSpec.ChamferedHullSpec));
        ChassisCollider->SetCollisionConvexMeshes(ConvexMeshes);
        if (UBodySetup* ColliderSetup = ChassisCollider->GetBodySetup())
        {
            for (FKConvexElem& Elem : ColliderSetup->AggGeom.ConvexElems)
            {
                Elem.SetContributeToMass(false);
            }
        }
        ChassisCollider->SetCollisionProfileName(TEXT("PhysicsActor"));
        ChassisCollider->SetUseCCD(true);
        ChassisCollider->SetNotifyRigidBodyCollision(true);
        ChassisCollider->BodyInstance.SetMaxDepenetrationVelocity(TourCollisionModel::CarMaxDepenetrationVelCmS);
        ChassisCollider->RecreatePhysicsState();
        ChassisCollider->BodyInstance.SetMaxDepenetrationVelocity(TourCollisionModel::CarMaxDepenetrationVelCmS);
        Chassis->BodyInstance.SetMaxDepenetrationVelocity(TourCollisionModel::CarMaxDepenetrationVelCmS);
        Chassis->BodyInstance.UpdateMassProperties();
    }
    else
    {
        Chassis->SetCollisionProfileName(TEXT("PhysicsActor"));
        Chassis->BodyInstance.SetMaxDepenetrationVelocity(TourCollisionModel::CarMaxDepenetrationVelCmS);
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
        FinalizeOfflineCapture();
        ReplayFinishHook = nullptr;
        FinishPresentation.Reset();
        QualifyingPbBanner.Reset();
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
    StopMenuBgmImmediate();
    if (Body && !Body->IsActorBeingDestroyed()) { Body->Destroy(); Body = nullptr; }
    if (MenuPrewarmer) { MenuPrewarmer->Reset(); MenuPrewarmer.Reset(); }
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
    if (!bStraight)
    {
        const TourSettings::ETourDamageMode SessionDmgMode =
            (bParticipantCar || IsSpectatorSession()) && Settings.DamageMode == TourSettings::ETourDamageMode::Realistic
            ? TourSettings::ETourDamageMode::Light
            : Settings.DamageMode;
        TireState.DamageState.SetMode(static_cast<TourDamage::EDamageMode>(SessionDmgMode));
    }
    if (bGT3 && !bStraight)
    {
        const auto& ActiveDesc = TourTrackRegistry::ById(ActiveTrackId());
        TireState.ApplyCircuitAeroAndBrakeDuct(ActiveDesc.DefaultAeroTrim, ActiveDesc.DefaultBrakeDuctOpening);
        TireState.AeroAirDensityKgM3 = TourAero::ComputeIsaAirDensityKgM3(
            ActiveDesc.AltitudeM, TourAero::AtmosphereConstants::SeaLevelTempC);
    }
    TourMfd::InitFromVehicleState(MfdState, TireState, Settings);
    TourMfd::BuildTelemetry(MfdState, TireState, Instruments.Mfd);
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
    LastRoadEdge = INDEX_NONE;
    bRunning = false;
    if (bTvBroadcastCamera)
    {
        TvDirector.OnFocusCarChanged();
        TvLosCheckAccumS = 0.0;
        bTvLastLosOccluded = false;
        TvAudioCutEnvelopeTimerS = 0.025;
    }
    bRecovering = false;
    bWrongWay = false;
    AiRecoveryState.Reset();
    ResetTrackRecoveryPrompt();
    if (!bParticipantCar)
    {
        StopGamepadHaptics();
    }
    if (bMultiReset) Lap.ResetGridSlot(ActiveGridSlot.StationOffsetM * 100., Route.Length);
    else Lap.ResetRun();
    TrackLimits.Reset();
    TrackLimitSteward.Reset(IsRaceCountingMode()
        ? TourRaceRules::EStewardRuleSet::RaceFiaA1
        : TourRaceRules::EStewardRuleSet::Qualifying);
    PrevStewardPos2D = FVector2D::ZeroVector;
    bHasPrevStewardPos2D = false;
    bCarFinishedRace = false;
    CarRawFinishTimeS = 0.0;
    PostFinishElapsedS = 0.0;
    if (!bParticipantCar)
    {
        ResetFinishPresentationState(/*bRestoreCameraView=*/true);
        LeaderTimingHistory.Reset();
        RaceAwarenessTracker.Reset();
        FastestLapToast.Reset();
    }
    Chase.Reset();
    Cue = {};
    Instruments.ResetRun();
    HudRuntimeState.ResetRun();
    TourMfd::BuildTelemetry(MfdState, TireState, Instruments.Mfd);
    ProximityRadar.Reset();
    LastSoundFrame = {};
    LastSoundFrame.Profile = TourSound::ToAudioVehicleProfile(Vehicle().AudioProfile);
    LastSoundFrame.RedlineRpm = Instruments.DisplayRedline;
    LastSoundFrame.Rpm = Instruments.Rpm;
    LastAudioRivalIndices.Reset();
    LastImpactAudioTime = -10.;
    LastGlobalImpactAudioTime = -10.;
    LastGlobalImpactIntensity = 0.f;
    if (DriveSound) DriveSound->ResetDrive();
    if (OfflineAudioCapturer) OfflineAudioCapturer->ResetDrive();
    if (Body)
    {
        Body->ResetExhaustBackfire();
        Body->GetRootComponent()->SetRelativeLocationAndRotation(FVector::ZeroVector, FRotator::ZeroRotator);
    }
    RacecraftMemory = {};
    CurrentRacecraftState = TourRace::ERacecraftState::FreeAir;
    PreviousSlip = 0.;
    if (Racer) Racer->ResetForStandingStart();
    if (!bParticipantCar)
    {
        StartSequence.Reset(bStartSequenceEnabled);
        if (IsValid(Circuit))
            Circuit->SyncStartLights(StartSequence, /*bInMenuShowcase=*/false, /*bAllowInstantGreenPulse=*/!bStraight);
        LiveCircuitSignalState.Reset();
        LiveCircuitSignals = {};
        UpdateLiveCircuitSignals(0.f);
    }
    if (!bParticipantCar && IsMultiCarSession())
    {
        for (int32 I = 1; I < RaceCars.Num(); ++I)
            if (ATourDriver* Car = RaceCars[I].Get())
                Car->ReturnToGrid();
        UpdateRaceSession(1.f / 60.f);
    }
}

namespace TourTrackRecovery
{
FEligibilityResult EvaluateEligibility(const FEligibilityInput& In)
{
    if (In.ActorUpZ < OverturnedEntryUpZ)
    {
        return {true, EReason::Overturned};
    }

    constexpr int32 SurfaceAsphalt = int32(TourTire::ESurface::DryAsphalt);
    constexpr int32 SurfaceKerb = int32(TourTire::ESurface::Kerb);
    if (In.CenterBeyondCm > 0.0 && In.CenterSurfaceKind != SurfaceAsphalt && In.CenterSurfaceKind != SurfaceKerb)
    {
        return {true, EReason::OffTrackCenter};
    }

    if (In.GrassOrGravelWheelCount >= 2 || In.bAnyDrivenWheelGrassOrGravel)
    {
        return {true, EReason::OffTrackWheels};
    }

    if (In.SpeedMps < StuckEntrySpeedMps && (In.HeadingErrorDeg > StuckEntryHeadingDeg || In.DistanceToWallCm < StuckEntryWallClearanceCm))
    {
        return {true, EReason::StuckBarrier};
    }

    return {false, EReason::None};
}

FEligibilityResult EvaluatePromptEntryCondition(const FEligibilityInput& In)
{
    if (In.ActorUpZ < OverturnedEntryUpZ)
    {
        return {true, EReason::Overturned};
    }

    if (In.SpeedMps < StuckEntrySpeedMps
        && (In.HeadingErrorDeg > StuckEntryHeadingDeg || In.DistanceToWallCm < StuckEntryWallClearanceCm))
    {
        return {true, EReason::StuckBarrier};
    }

    constexpr int32 SurfaceAsphalt = int32(TourTire::ESurface::DryAsphalt);
    constexpr int32 SurfaceKerb = int32(TourTire::ESurface::Kerb);
    const bool bCenterOutsideSurface = (In.CenterSurfaceKind != SurfaceAsphalt && In.CenterSurfaceKind != SurfaceKerb);
    const bool bAllWheelsOutsideCorridor = (In.OnTrackWheelCount <= 0)
        && (In.MinWheelBeyondCorridorCm >= OffTrackEntryMinWheelMarginCm);
    const bool bCenterOutsideCorridor = (In.CenterBeyondCorridorCm >= OffTrackEntryCenterMarginCm);
    if (bCenterOutsideSurface && bAllWheelsOutsideCorridor && bCenterOutsideCorridor)
    {
        return {true, EReason::OffTrackCenter};
    }

    return {false, EReason::None};
}

bool EvaluatePromptExitCondition(const FEligibilityInput& In)
{
    const bool bUpright = (In.ActorUpZ >= OverturnedExitUpZ);
    const bool bNotStuck = (In.SpeedMps >= StuckExitSpeedMps)
        || (In.HeadingErrorDeg <= StuckExitHeadingDeg && In.DistanceToWallCm >= StuckExitWallClearanceCm);
    const bool bClearlyOnTrack = (In.CenterBeyondCorridorCm <= OffTrackExitCenterMarginCm)
        && (In.OnTrackWheelCount >= OffTrackExitMinOnTrackWheels);
    return bUpright && bNotStuck && bClearlyOnTrack;
}

bool UpdatePromptState(FPromptState& State, double Dt, const FEligibilityInput& In)
{
    const double StepDt = (FMath::IsFinite(Dt) && Dt > 0.0)
        ? FMath::Min(Dt, MaxPromptStepDtS)
        : 0.0;

    const FEligibilityResult Entry = EvaluatePromptEntryCondition(In);

    if (!State.bVisible)
    {
        if (!Entry.bEligible)
        {
            State.EntryDwellSeconds = 0.0;
            State.ActiveReason = EReason::None;
            return false;
        }

        State.EntryDwellSeconds += StepDt;
        const double RequiredDwellS =
            (Entry.Reason == EReason::Overturned || Entry.Reason == EReason::StuckBarrier)
            ? CriticalEntryDwellS
            : OffTrackEntryDwellS;

        if (State.EntryDwellSeconds >= RequiredDwellS)
        {
            State.bVisible = true;
            State.ActiveReason = Entry.Reason;
            State.VisibleHoldSeconds = 0.0;
            State.ExitDwellSeconds = 0.0;
        }
        return State.bVisible;
    }

    State.VisibleHoldSeconds += StepDt;
    if (Entry.bEligible)
    {
        State.ActiveReason = Entry.Reason;
        State.ExitDwellSeconds = 0.0;
        return true;
    }

    if (EvaluatePromptExitCondition(In))
    {
        State.ExitDwellSeconds += StepDt;
        if (State.VisibleHoldSeconds >= MinVisibleHoldS && State.ExitDwellSeconds >= OnTrackExitDwellS)
        {
            State.Reset();
            return false;
        }
    }
    else
    {
        // Inside spatial hysteresis deadband: reset exit dwell so lateral jitter cannot erode exit.
        State.ExitDwellSeconds = 0.0;
    }

    return true;
}

FCarTrackSpot SelectSafeRecoverySpot(
    double CurrentStationCm,
    double TrackLengthCm,
    double TrackHalfWidthCm,
    const TArray<FCarTrackSpot>& OccupiedAiSpots)
{
    auto WrapS = [TrackLengthCm](double S) -> double
    {
        if (TrackLengthCm <= 1.e-3) return S;
        double W = FMath::Fmod(S, TrackLengthCm);
        if (W < 0.0) W += TrackLengthCm;
        return W;
    };
    auto WrappedDeltaS = [TrackLengthCm](double A, double B) -> double
    {
        double D = A - B;
        if (TrackLengthCm > 1.e-3)
        {
            while (D > 0.5 * TrackLengthCm) D -= TrackLengthCm;
            while (D < -0.5 * TrackLengthCm) D += TrackLengthCm;
        }
        return D;
    };

    const double BaseS = WrapS(CurrentStationCm);
    if (OccupiedAiSpots.IsEmpty())
    {
        return FCarTrackSpot{BaseS, 0.0};
    }

    // Keep lateral nudge safely inside asphalt roadway (~1.2 m margin inside white edge).
    const double LatNudge = FMath::Clamp(TrackHalfWidthCm - 240.0, 0.0, 340.0);
    const FCarTrackSpot Candidates[] = {
        {BaseS, 0.0},
        {BaseS, LatNudge},
        {BaseS, -LatNudge},
        {WrapS(BaseS - 850.0), 0.0},
        {WrapS(BaseS - 850.0), LatNudge},
        {WrapS(BaseS - 850.0), -LatNudge},
        {WrapS(BaseS - 1700.0), 0.0},
        {WrapS(BaseS + 850.0), 0.0},
        {WrapS(BaseS - 2550.0), 0.0},
    };

    constexpr double MinLongClearCm = 750.0;
    constexpr double MinLatClearCm = 340.0;

    int32 BestFallbackIdx = 0;
    double BestFallbackDistSq = -1.0;

    for (int32 CIdx = 0; CIdx < UE_ARRAY_COUNT(Candidates); ++CIdx)
    {
        const FCarTrackSpot& Cand = Candidates[CIdx];
        bool bClear = true;
        double MinDistSq = TNumericLimits<double>::Max();
        for (const FCarTrackSpot& Ai : OccupiedAiSpots)
        {
            const double Ds = WrappedDeltaS(Cand.StationCm, Ai.StationCm);
            const double Dl = Cand.LateralCm - Ai.LateralCm;
            MinDistSq = FMath::Min(MinDistSq, Ds * Ds + Dl * Dl);
            if (FMath::Abs(Ds) < MinLongClearCm && FMath::Abs(Dl) < MinLatClearCm)
            {
                bClear = false;
            }
        }
        if (bClear)
        {
            return Cand;
        }
        if (MinDistSq > BestFallbackDistSq)
        {
            BestFallbackDistSq = MinDistSq;
            BestFallbackIdx = CIdx;
        }
    }
    return Candidates[BestFallbackIdx];
}
} // namespace TourTrackRecovery

namespace TourMfd
{
void InitFromVehicleState(
    FRuntimeState& State,
    const TourUltra::FVehicleState& VehicleState,
    const TourSettings::FTourSettings& Settings)
{
    State.Reset();
    State.VehicleId = VehicleState.Profile.VehicleId;
    const auto& Ebd = VehicleState.BrakeControllerConfig.Ebd;
    const auto& Master = VehicleState.BrakeControllerConfig.Hardware.Master;
    const double BaseShare = FMath::IsFinite(Ebd.BaseFrontShare)
        ? Ebd.BaseFrontShare
        : TourBrakeHardware::Constants::DefaultFrontShare;
    const double SafeMin = FMath::Max(
        FMath::Max(Ebd.MinFrontShare, Master.EbdMinShare),
        BaseShare - BrakeBiasMaxDeltaShare);
    const double SafeMax = FMath::Min(
        FMath::Min(Ebd.MaxFrontShare, Master.EbdMaxShare),
        BaseShare + BrakeBiasMaxDeltaShare);

    State.BaseFrontShare = BaseShare;
    State.MinFrontShare = FMath::Min(SafeMin, BaseShare);
    State.MaxFrontShare = FMath::Max(SafeMax, BaseShare);
    State.LiveFrontShare = FMath::Clamp(BaseShare, State.MinFrontShare, State.MaxFrontShare);
    State.bBrakeBiasEditable = VehicleState.Profile.bGT3()
        && !VehicleState.bPhysicsCompat
        && Master.bMechanicalBalanceBar;
    State.SelectedRow = State.bBrakeBiasEditable
        ? ETourMfdRow::BrakeBias
        : ETourMfdRow::TractionControl;
    State.LiveTcTier = TourSettings::QuantizeTcLevel(VehicleState.AssistConfig.TcLevel);
    State.LiveAbsMode = VehicleState.BrakeControllerConfig.Abs.bEnabled
        ? VehicleState.BrakeControllerConfig.Abs.Mode
        : TourBrakeController::EAbsMode::Off;
    State.SyncedSettingsTcLevel = Settings.TcLevel;
    State.SyncedSettingsAbsMode = Settings.AbsMode;
    State.bSyncedSettingsAbs = Settings.bAbs;
    State.bDirtyBias = false;
    State.bDirtyTc = false;
    State.bDirtyAbs = false;
    State.ActiveRemainS = 0.0;
    State.RepeatCooldownS = 0.0;
    State.LastHeldAdjustDir = 0;
    State.bInitialized = true;
}

void SyncFromSettingsIfChanged(
    FRuntimeState& State,
    const TourSettings::FTourSettings& Settings,
    const TourUltra::FVehicleState& VehicleState)
{
    if (!State.bInitialized)
    {
        InitFromVehicleState(State, VehicleState, Settings);
        return;
    }
    if (!FMath::IsNearlyEqual(State.SyncedSettingsTcLevel, Settings.TcLevel, 1.e-6))
    {
        State.SyncedSettingsTcLevel = Settings.TcLevel;
        State.LiveTcTier = TourSettings::QuantizeTcLevel(VehicleState.AssistConfig.TcLevel);
        State.bDirtyTc = false;
    }
    if (State.bSyncedSettingsAbs != Settings.bAbs || State.SyncedSettingsAbsMode != Settings.AbsMode)
    {
        State.bSyncedSettingsAbs = Settings.bAbs;
        State.SyncedSettingsAbsMode = Settings.AbsMode;
        State.LiveAbsMode = VehicleState.BrakeControllerConfig.Abs.bEnabled
            ? VehicleState.BrakeControllerConfig.Abs.Mode
            : TourBrakeController::EAbsMode::Off;
        State.bDirtyAbs = false;
    }
}

bool StepRow(FRuntimeState& State, int32 Delta)
{
    if (!State.bInitialized || Delta == 0) return false;
    constexpr int32 RowCount = static_cast<int32>(ETourMfdRow::Count);
    const int32 Cur = static_cast<int32>(State.SelectedRow);
    const int32 Step = (Delta > 0) ? 1 : -1;
    const int32 Next = (Cur + Step + RowCount) % RowCount;
    State.SelectedRow = static_cast<ETourMfdRow>(Next);
    State.ActiveRemainS = ActiveHoldDurationS;
    return true;
}

bool AdjustSelected(FRuntimeState& State, int32 Delta)
{
    if (!State.bInitialized || Delta == 0) return false;
    const int32 Dir = (Delta > 0) ? 1 : -1;
    State.ActiveRemainS = ActiveHoldDurationS;

    switch (State.SelectedRow)
    {
    case ETourMfdRow::BrakeBias:
    {
        if (!State.bBrakeBiasEditable) return false;
        const double OffsetSteps = FMath::RoundToDouble((State.LiveFrontShare - State.BaseFrontShare) / BrakeBiasStepShare);
        const double Candidate = State.BaseFrontShare + (OffsetSteps + double(Dir)) * BrakeBiasStepShare;
        const double Clamped = FMath::Clamp(Candidate, State.MinFrontShare, State.MaxFrontShare);
        if (FMath::IsNearlyEqual(Clamped, State.LiveFrontShare, 1.e-9)) return false;
        State.LiveFrontShare = Clamped;
        State.bDirtyBias = true;
        return true;
    }
    case ETourMfdRow::TractionControl:
    {
        const int32 Cur = static_cast<int32>(State.LiveTcTier);
        const int32 Next = FMath::Clamp(Cur + Dir, 0, static_cast<int32>(TourSettings::ETcLevel::High));
        if (Next == Cur) return false;
        State.LiveTcTier = static_cast<TourSettings::ETcLevel>(Next);
        State.bDirtyTc = true;
        return true;
    }
    case ETourMfdRow::Abs:
    {
        const int32 Cur = static_cast<int32>(State.LiveAbsMode);
        const int32 Next = FMath::Clamp(Cur + Dir, 0, static_cast<int32>(TourBrakeController::EAbsMode::Strong));
        if (Next == Cur) return false;
        State.LiveAbsMode = static_cast<TourBrakeController::EAbsMode>(Next);
        State.bDirtyAbs = true;
        return true;
    }
    default:
        return false;
    }
}

void TickTimer(FRuntimeState& State, double Dt)
{
    if (!FMath::IsFinite(Dt) || Dt <= 0.0) return;
    if (State.ActiveRemainS > 0.0)
    {
        State.ActiveRemainS = FMath::Max(0.0, State.ActiveRemainS - Dt);
    }
    if (State.RepeatCooldownS > 0.0)
    {
        State.RepeatCooldownS = FMath::Max(0.0, State.RepeatCooldownS - Dt);
    }
}

void ApplyToVehicleState(const FRuntimeState& State, TourUltra::FVehicleState& VehicleState)
{
    if (!State.bInitialized || VehicleState.bPhysicsCompat) return;
    if (State.bDirtyBias && State.bBrakeBiasEditable && VehicleState.Profile.bGT3())
    {
        const double ClampedShare = FMath::Clamp(State.LiveFrontShare, State.MinFrontShare, State.MaxFrontShare);
        VehicleState.BrakeControllerConfig.Ebd.BaseFrontShare = ClampedShare;
        VehicleState.BrakeControllerConfig.Hardware.Master.FrontShare = ClampedShare;
        VehicleState.BrakeControllerState.Ebd.FrontShare = ClampedShare;
    }
    if (State.bDirtyTc)
    {
        VehicleState.AssistConfig.TcLevel = TourSettings::TcLevelToScalar(State.LiveTcTier);
        VehicleState.AssistConfig.Tc2Level = VehicleState.Profile.bGT3()
            ? TourSettings::Tc2LevelForVehicle(State.LiveTcTier, VehicleState.Profile.VehicleId)
            : -1.0;
    }
    if (State.bDirtyAbs)
    {
        TourBrakeController::ApplyAbsMode(VehicleState.BrakeControllerConfig.Abs, State.LiveAbsMode);
    }
}

void BuildTelemetry(
    const FRuntimeState& State,
    const TourUltra::FVehicleState& VehicleState,
    FTourMfdTelemetry& Out)
{
    Out = FTourMfdTelemetry{};
    if (!State.bInitialized) return;
    const double LiveShare = (State.bBrakeBiasEditable && State.bDirtyBias)
        ? FMath::Clamp(State.LiveFrontShare, State.MinFrontShare, State.MaxFrontShare)
        : VehicleState.BrakeControllerConfig.Ebd.BaseFrontShare;
    const TourSettings::ETcLevel TcTier = State.bDirtyTc
        ? State.LiveTcTier
        : TourSettings::QuantizeTcLevel(VehicleState.AssistConfig.TcLevel);
    const TourBrakeController::EAbsMode AbsMode = State.bDirtyAbs
        ? State.LiveAbsMode
        : (VehicleState.BrakeControllerConfig.Abs.bEnabled
            ? VehicleState.BrakeControllerConfig.Abs.Mode
            : TourBrakeController::EAbsMode::Off);

    Out.SelectedRow = State.SelectedRow;
    Out.BrakeBiasFrontPct = float(LiveShare * 100.0);
    Out.BrakeBiasBasePct = float(State.BaseFrontShare * 100.0);
    Out.BrakeBiasDeltaPct = float((LiveShare - State.BaseFrontShare) * 100.0);
    Out.BrakeBiasMinPct = float(State.MinFrontShare * 100.0);
    Out.BrakeBiasMaxPct = float(State.MaxFrontShare * 100.0);
    Out.TcTierIndex = static_cast<int32>(TcTier);
    Out.TcLevel = float(TourSettings::TcLevelToScalar(TcTier));
    Out.Tc2Level = VehicleState.Profile.bGT3()
        ? float(FMath::Max(0.0, TourSettings::Tc2LevelForVehicle(TcTier, VehicleState.Profile.VehicleId)))
        : 0.0f;
    Out.AbsModeIndex = static_cast<int32>(AbsMode);
    Out.ActiveRemainS = float(FMath::Max(0.0, State.ActiveRemainS));
    Out.ActiveAlpha = (State.ActiveRemainS <= 0.0)
        ? 0.0f
        : float(FMath::Clamp(State.ActiveRemainS / FadeOutDurationS, 0.0, 1.0));
    Out.bVisible = (State.ActiveRemainS > 0.0);
    Out.bBrakeBiasEditable = State.bBrakeBiasEditable;
    Out.bValid = true;
}
} // namespace TourMfd

bool ATourDriver::AdjustMfdRow(int32 Delta)
{
    const bool bChanged = TourMfd::StepRow(MfdState, Delta);
    TourMfd::BuildTelemetry(MfdState, TireState, Instruments.Mfd);
    return bChanged;
}

bool ATourDriver::AdjustMfdValue(int32 Delta)
{
    const bool bChanged = TourMfd::AdjustSelected(MfdState, Delta);
    SyncMfdToPhysics();
    TourMfd::BuildTelemetry(MfdState, TireState, Instruments.Mfd);
    return bChanged;
}

void ATourDriver::SyncMfdToPhysics()
{
    if (bParticipantCar || bAutoDrive || !bUltra || bPhysicsCompat) return;
    TourMfd::SyncFromSettingsIfChanged(MfdState, Settings, TireState);
    TourMfd::ApplyToVehicleState(MfdState, TireState);
}

void ATourDriver::ResetTrackRecoveryPrompt()
{
    TrackRecoveryPrompt.Reset();
    bTrackRecoveryEligible = false;
}

bool ATourDriver::BuildTrackRecoveryInput(TourTrackRecovery::FEligibilityInput& OutInput) const
{
    OutInput = {};
    if (bParticipantCar || !IsManualDrive() || bStraight || bMenu || IsSpectatorSession()
        || IsStartHoldActive() || IsPauseMenuOpen() || IsSettingsOpen() || Route.Length <= 0. || !Chassis)
    {
        return false;
    }

    const FVector Position = GetActorLocation();
    const FVector Forward = GetActorForwardVector();
    const FVector Up = GetActorUpVector();
    const FVector VelocityMps = Chassis->GetPhysicsLinearVelocity() * 0.01;
    const TourDrive::FProjection Road = Route.Project3D(Position, LastRoadEdge);
    const double HalfW = Route.HalfWidthAtEdge(Road.Edge);
    const double SignedAcross = FVector2D::CrossProduct(Road.Tangent, FVector2D(Position) - Road.Point);
    const double CenterBeyondCm = Road.Distance - HalfW;
    const TourCircuit::FGroundSurfaceGrid* SurfaceGrid = IsValid(Circuit) ? Circuit->GetGroundSurfaceGrid().Get() : nullptr;
    const double KerbW = (Route.Survey.IsValid() && Route.Survey->KerbStyle.WidthCm > 0.0)
        ? Route.Survey->KerbStyle.WidthCm
        : TourDrive::FTrackLimits::KerbWidthCm;
    const double CenterKerbMidProbe = (SignedAcross >= 0.0 ? 1.0 : -1.0) * (HalfW + 0.5 * KerbW);
    const bool bCenterHasKerb = Route.Survey.IsValid()
        && Route.Survey->KerbRumbleAt(Road.Along, CenterKerbMidProbe, HalfW) > TourContactSim::KerbEnvelopeThreshold;

    OutInput.CenterBeyondCm = CenterBeyondCm;
    OutInput.CenterBeyondCorridorCm = CenterBeyondCm - (bCenterHasKerb ? KerbW : 0.0);
    OutInput.CenterSurfaceKind = Route.Survey.IsValid()
        ? TourContactSim::ClassifyTrackSurface(*Route.Survey, SurfaceGrid, Position.X, Position.Y, Road.Along, SignedAcross, HalfW, CenterBeyondCm)
        : ((CenterBeyondCm <= 1.e-6) ? int32(TourTire::ESurface::DryAsphalt) : int32(TourTire::ESurface::Grass));
    OutInput.ActorUpZ = Up.Z;
    OutInput.SpeedMps = VelocityMps.Size2D();

    const FVector2D Fwd2D = FVector2D(Forward.X, Forward.Y).GetSafeNormal();
    const double HeadingDot = Fwd2D.IsNearlyZero() ? 0.0 : FMath::Clamp(FVector2D::DotProduct(Fwd2D, Road.Tangent), -1.0, 1.0);
    OutInput.HeadingErrorDeg = FMath::RadiansToDegrees(FMath::Acos(HeadingDot));

    const int32 WallSide = (SignedAcross >= 0.0) ? 1 : 0;
    const double WallDistCm = Route.WallAtEdge(Road.Edge, WallSide);
    OutInput.DistanceToWallCm = FMath::Max(0.0, WallDistCm - Road.Distance);

    // Evaluate all 4 wheel world positions using the exact same track survey & 5-surface GroundSurfaceGrid.
    const double FrontCm = Body ? Body->Layout().Front : 145.0;
    const double RearCm = Body ? Body->Layout().Rear : 145.0;
    const double LongOff[4] = {FrontCm, FrontCm, -RearCm, -RearCm};
    const FVector2D Pos2D(Position.X, Position.Y);
    const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);
    const ETourDrivetrainLayout DrivetrainLayout = Vehicle().DrivetrainLayout;

    OutInput.OnTrackWheelCount = 0;
    double MinWheelBeyondCorridor = TNumericLimits<double>::Max();
    for (int32 I = 0; I < 4; ++I)
    {
        const double WheelHalfTrackCm = Body ? Body->Layout().HalfTrackFor(I) : 85.0;
        const double LatOffCm = (I % 2) ? WheelHalfTrackCm : -WheelHalfTrackCm;
        const FVector2D WheelPos = Pos2D + Fwd2D * LongOff[I] + Right2D * LatOffCm;
        const TourDrive::FProjection WP = Route.Project3D(FVector(WheelPos.X, WheelPos.Y, Position.Z), Road.Edge);
        const double WlHalfW = Route.HalfWidthAtEdge(WP.Edge);
        const double WlAcross = FVector2D::CrossProduct(WP.Tangent, WheelPos - WP.Point);
        const double WlBeyond = WP.Distance - WlHalfW;
        const double WlKerbMidProbe = (WlAcross >= 0.0 ? 1.0 : -1.0) * (WlHalfW + 0.5 * KerbW);
        const bool bWlHasKerb = Route.Survey.IsValid()
            && Route.Survey->KerbRumbleAt(WP.Along, WlKerbMidProbe, WlHalfW) > TourContactSim::KerbEnvelopeThreshold;
        const double WlBeyondCorridor = WlBeyond - (bWlHasKerb ? KerbW : 0.0);
        MinWheelBeyondCorridor = FMath::Min(MinWheelBeyondCorridor, WlBeyondCorridor);

        const int32 WlSurface = Route.Survey.IsValid()
            ? TourContactSim::ClassifyTrackSurface(*Route.Survey, SurfaceGrid, WheelPos.X, WheelPos.Y, WP.Along, WlAcross, WlHalfW, WlBeyond)
            : ((WlBeyond <= 1.e-6) ? int32(TourTire::ESurface::DryAsphalt) : int32(TourTire::ESurface::Grass));
        const bool bOnAsphaltOrKerb = (WlSurface == int32(TourTire::ESurface::DryAsphalt)
            || WlSurface == int32(TourTire::ESurface::Kerb));
        if (bOnAsphaltOrKerb)
        {
            ++OutInput.OnTrackWheelCount;
        }
        const bool bGrassOrGravel = (WlSurface == int32(TourTire::ESurface::Grass) || WlSurface == int32(TourTire::ESurface::Gravel));
        if (bGrassOrGravel)
        {
            ++OutInput.GrassOrGravelWheelCount;
            if (IsDrivenWheel(DrivetrainLayout, I))
            {
                OutInput.bAnyDrivenWheelGrassOrGravel = true;
            }
        }
    }
    OutInput.MinWheelBeyondCorridorCm = MinWheelBeyondCorridor;
    return true;
}

TourTrackRecovery::FEligibilityResult ATourDriver::EvaluateTrackRecoveryEligibility() const
{
    TourTrackRecovery::FEligibilityInput In;
    if (!BuildTrackRecoveryInput(In))
    {
        return {};
    }
    return TourTrackRecovery::EvaluateEligibility(In);
}

bool ATourDriver::RecoverPlayerToTrack()
{
    const TourTrackRecovery::FEligibilityResult Elig = EvaluateTrackRecoveryEligibility();
    if (!Elig.bEligible)
    {
        return false;
    }

    const FVector CurrentPos = GetActorLocation();
    const TourDrive::FProjection Road = Route.Project3D(CurrentPos, LastRoadEdge);
    const double HalfW = Route.HalfWidthAtEdge(Road.Edge);

    // Gather live AI car positions so we never recover the player inside an AI car.
    TArray<TourTrackRecovery::FCarTrackSpot> OccupiedAi;
    if (IsMultiCarSession())
    {
        OccupiedAi.Reserve(RaceCars.Num());
        for (int32 I = 1; I < RaceCars.Num(); ++I)
        {
            const ATourDriver* AiCar = RaceCars[I].Get();
            if (!IsValid(AiCar)) continue;
            const FVector AiPos = AiCar->GetActorLocation();
            const TourDrive::FProjection AiProj = Route.Project3D(AiPos, AiCar->LastRoadEdge);
            const double AiLat = FVector2D::CrossProduct(AiProj.Tangent, FVector2D(AiPos) - AiProj.Point);
            OccupiedAi.Add(TourTrackRecovery::FCarTrackSpot{AiProj.Along, AiLat});
        }
    }

    const TourTrackRecovery::FCarTrackSpot TargetSpot = TourTrackRecovery::SelectSafeRecoverySpot(
        Road.Along, Route.Length, HalfW, OccupiedAi);

    TourRace::FGridSlotSpec RecoverySlot;
    RecoverySlot.StationOffsetM = TargetSpot.StationCm * 0.01;
    RecoverySlot.LateralOffsetM = TargetSpot.LateralCm * 0.01;
    const FTransform RecoveryTx = TourRace::ComputeGridTransform(Route, RecoverySlot, TourModeInternal::GridOrigin.Z);

    if (ManualLog.File)
    {
        RecordManual(TEXT("recover"));
    }

    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    SetActorLocationAndRotation(
        RecoveryTx.GetLocation(),
        RecoveryTx.GetRotation().Rotator(),
        false, nullptr, ETeleportType::TeleportPhysics);
    LastRoadEdge = INDEX_NONE;
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);

    // P1-2: Atomically reset transient physics kinematics, boost, airbrake,
    // brake pedal/ABS/EBD valve state, and loose-surface debris while preserving
    // long-horizon race state (tire temps/wear, brake rotor temps, lap, SoC, and AI cars).
    Powertrain = {};
    TireState.ResetForTrackRecovery();
    const double SafeIdleRpm = TireState.EngineRpm;
    for (int32 I = 0; I < 4; ++I)
    {
        Spin[I] = 0.f;
    }
    if (ContactSim) ContactSim->Invalidate();
    AutoBrakeAidPedal = 0.;
    AutoBrakeAssistState = {};
    Steer = 0.f;
    ManualDriverSteerDeg = 0.f;
    CountersteerAssistState.Reset();
    ThrottleInput = BrakeInput = SteeringInput = 0.f;
    Speed = 0.;
    bRecovering = false;
    bWrongWay = false;
    AiRecoveryState.Reset();
    ResetTrackRecoveryPrompt();
    TrackLimitSteward.NotifyTrackRecovery();
    TrackLimits.Reset();
    PrevStewardPos2D = FVector2D::ZeroVector;
    bHasPrevStewardPos2D = false;
    Lap.Previous = TargetSpot.StationCm;
    Chase.Reset();
    Instruments.ResetHudVisualHistory();
    ProximityRadar.Reset();
    Instruments.Gear = bGT3 ? 1 : 0;
    Instruments.Rpm = SafeIdleRpm;
    PendingImpactDeltaVMps = 0.;
    StopGamepadHaptics();
    if (Body)
    {
        Body->ResetExhaustBackfire();
        Body->GetRootComponent()->SetRelativeLocationAndRotation(FVector::ZeroVector, FRotator::ZeroRotator);
    }

    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        if (PC->PlayerCameraManager)
        {
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
        }
    }
    if (IsMultiCarSession())
    {
        UpdateRaceSession(1.f / 60.f);
    }

    UE_LOG(LogTemp, Display, TEXT("TOUR player recover to track reason=%d station=%.1f m lat=%.2f m"),
        int32(Elig.Reason), TargetSpot.StationCm * 0.01, TargetSpot.LateralCm * 0.01);
    return true;
}

TourAI::FAIRecoveryOutput ATourDriver::StepAiTrackRecovery(float Dt, const FVector& Position,
    const FVector& Forward, const FVector& Velocity, const TourDrive::FProjection& Road, double GravelFrac)
{
    TourAI::FAIRecoveryInput In;
    In.Dt = double(Dt);
    In.SpeedMps = Velocity.Size2D();
    const FVector2D Fwd2D = FVector2D(Forward).GetSafeNormal();
    In.SignedForwardSpeedMps = FVector2D(Velocity) | Fwd2D;
    In.HeadingErrorRad = FMath::Atan2(
        FVector2D::CrossProduct(Road.Tangent, Fwd2D),
        FMath::Clamp(Road.Tangent | Fwd2D, -1.0, 1.0));
    In.LateralM = FVector2D::CrossProduct(Road.Tangent, FVector2D(Position) - Road.Point) * 0.01;
    In.TrackHalfWidthM = Route.HalfWidthAtEdge(Road.Edge) * 0.01;
    In.CarHalfWidthM = Chassis ? FMath::Max(0.85, Chassis->GetScaledBoxExtent().Y * 0.01) : 1.0;
    In.GravelFraction = GravelFrac;
    In.PositionZCm = Position.Z;
    In.FallOutFloorZCm = Route.FallOutFloorZCm();
    In.ActorUpZ = GetActorUpVector().Z;
    In.StalledSeconds = StalledSeconds;
    In.RefSpeedMps = (Racer && Racer->Speed.IsValidIndex(Road.Edge)) ? Racer->Speed[Road.Edge] : 40.0;
    In.StationM = Road.Along * 0.01;
    In.TrackLengthM = Route.Length * 0.01;
    In.CurrentGear = TireState.Gear;
    In.EgoCarIndex = DriverIdentity.CarIndex;
    In.bIsGT3 = bGT3;
    In.bStartHold = IsStartHoldActive();

    TStaticArray<TourAI::FCarKinematicInput, 16> KinCars;
    int32 NumKin = 0;
    const ATourDriver* SessionHost = SessionOwner ? SessionOwner.Get() : this;
    if (SessionHost && SessionHost->CarTrackStates.Num() > 1)
    {
        for (const TourRace::FCarTrackState& St : SessionHost->CarTrackStates)
        {
            if (NumKin >= 16) break;
            TourAI::FCarKinematicInput& K = KinCars[NumKin++];
            K.CarIndex = St.CarIndex;
            K.StationM = St.StationM;
            K.LateralM = St.LateralM;
            K.SpeedMps = St.SpeedMps;
            K.HalfWidthM = St.HalfWidthM;
            K.HalfLengthM = St.HalfLengthM;
            K.FrontOverhangM = St.FrontOverhangM;
            K.RearOverhangM = St.RearOverhangM;
            K.bRecovering = St.bRecovering;
        }
    }
    In.AllCars = (NumKin > 0) ? KinCars.GetData() : nullptr;
    In.NumCars = NumKin;
    return TourAI::FTourAIRecoveryController::Step(In, AiRecoveryState);
}

bool ATourDriver::RecoverAiCarToTrack()
{
    if (!Chassis || Route.Length <= 1.0) return false;
    const FVector CurrentPos = GetActorLocation();
    const TourDrive::FProjection Road = Route.Project3D(CurrentPos, LastRoadEdge);
    const double HalfW = Route.HalfWidthAtEdge(Road.Edge);

    TArray<TourTrackRecovery::FCarTrackSpot> Occupied;
    const ATourDriver* SessionHost = SessionOwner ? SessionOwner.Get() : this;
    if (SessionHost && SessionHost->RaceCars.Num() > 1)
    {
        Occupied.Reserve(SessionHost->RaceCars.Num());
        for (const ATourDriver* Other : SessionHost->RaceCars)
        {
            if (!IsValid(Other) || Other == this) continue;
            const FVector OtherPos = Other->GetActorLocation();
            const TourDrive::FProjection OtherProj = Route.Project3D(OtherPos, Other->LastRoadEdge);
            const double OtherLat = FVector2D::CrossProduct(OtherProj.Tangent, FVector2D(OtherPos) - OtherProj.Point);
            Occupied.Add(TourTrackRecovery::FCarTrackSpot{OtherProj.Along, OtherLat});
        }
    }

    const TourTrackRecovery::FCarTrackSpot TargetSpot = TourTrackRecovery::SelectSafeRecoverySpot(
        Road.Along, Route.Length, HalfW, Occupied);
    TourRace::FGridSlotSpec RecoverySlot;
    RecoverySlot.StationOffsetM = TargetSpot.StationCm * 0.01;
    RecoverySlot.LateralOffsetM = TargetSpot.LateralCm * 0.01;
    const FTransform RecoveryTx = TourRace::ComputeGridTransform(Route, RecoverySlot, TourModeInternal::GridOrigin.Z);

    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    SetActorLocationAndRotation(
        RecoveryTx.GetLocation(), RecoveryTx.GetRotation().Rotator(),
        false, nullptr, ETeleportType::TeleportPhysics);
    LastRoadEdge = INDEX_NONE;
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);

    Powertrain = {};
    TireState.ResetForTrackRecovery();
    for (int32 I = 0; I < 4; ++I) Spin[I] = 0.f;
    if (ContactSim) ContactSim->Invalidate();
    if (Racer) Racer->ResetForStandingStart();
    Steer = 0.f;
    ThrottleInput = BrakeInput = SteeringInput = 0.f;
    Speed = 0.;
    StalledSeconds = 0.;
    bRecovering = false;
    bWrongWay = false;
    AiRecoveryState.Reset();
    TrackLimits.Reset();
    PrevStewardPos2D = FVector2D::ZeroVector;
    bHasPrevStewardPos2D = false;
    Lap.Previous = TargetSpot.StationCm;
    Instruments.ResetHudVisualHistory();
    UE_LOG(LogTemp, Warning, TEXT("TOUR AI[%s] safe teleport recovery station=%.1f m lat=%.2f m"),
        *DriverIdentity.ShortCode, TargetSpot.StationCm * 0.01, TargetSpot.LateralCm * 0.01);
    return true;
}

void ATourDriver::UpdateProximityRadar(float Dt)
{
    const ATourDriver* Focus = GetFocusedCar();
    if (!Focus) Focus = this;
    const bool bSpectateBroadcastActive = IsSpectatorSession() && HudRuntimeState.IsSpectateBroadcastHudEnabled();
    const bool bFinishBlocking = IsFinishSequenceActive() && !IsManualCooldownActive();
    const bool bAllowed = TourRadar::ShouldUpdateProximityRadar(
        bParticipantCar,
        Settings.bHud,
        Settings.bShowProximityRadar,
        bMenu,
        IsSettingsOpen(),
        IsPauseMenuOpen(),
        IsRaceResultsOpen(),
        bFinishBlocking,
        bInspect,
        Route.Length > 0.0,
        IsMultiCarSession(),
        IsStartHoldActive(),
        bSpectateBroadcastActive,
        IsTvBroadcastCameraActive(),
        GetStartSequence().bEnabled,
        GetRaceElapsedSeconds(),
        Focus->Speed,
        FMath::Abs(Focus->Instruments.SteerDeg));

    if (!bAllowed)
    {
        ProximityRadar.Reset();
        return;
    }

    auto MakePose = [](const ATourDriver* Driver) -> TourRadar::FCarPoseInput
    {
        TourRadar::FCarPoseInput Pose;
        Pose.WorldPosCm = Driver->GetActorLocation();
        Pose.WorldForward = Driver->GetActorForwardVector();
        Pose.WorldVelCmps = Driver->Chassis ? Driver->Chassis->GetPhysicsLinearVelocity() : Driver->GetVelocity();
        Pose.LengthM = Driver->Vehicle().LengthM;
        Pose.WidthM = Driver->Vehicle().WidthM;
        return Pose;
    };

    const TourRadar::FCarPoseInput FocusPose = MakePose(Focus);
    TArray<TourRadar::FCarPoseInput, TInlineAllocator<16>> RivalPoses;
    const int32 CarCount = GetRaceCarCount();
    for (int32 I = 0; I < CarCount; ++I)
    {
        const ATourDriver* Other = GetRaceCar(I);
        if (!IsValid(Other) || Other == Focus) continue;
        RivalPoses.Add(MakePose(Other));
    }

    TourRadar::UpdateState(ProximityRadar, Dt, true, FocusPose, RivalPoses);
}

void ATourDriver::UpdateLiveCircuitSignals(float Dt)
{
    if (bParticipantCar)
    {
        return;
    }

    TourCircuitSignals::FEvaluationInput In;
    In.Dt = Dt;
    In.StartSequence = StartSequence;
    In.bAllowInstantGreenPulse = !bStraight;
    In.TrackLengthM = float(FMath::Max(0.0, Route.Length * 0.01));
    In.SectorFractions[0] = float(Instruments.GetSectorFraction(0));
    In.SectorFractions[1] = float(Instruments.GetSectorFraction(1));
    In.bMultiCarSession = IsMultiCarSession();
    In.bQualifyingMode = !IsRaceCountingMode();
    In.bFinalLapActive = IsFinalLapActive();
    In.bCheckeredActive = IsCheckeredBannerActive() || IsFinishSequenceActive();
    In.bInMenuShowcase = bMenu;
    In.bRenderStabilityFreeze = bMenu || TourCircuitSignals::ShouldFreezeForCommandLine(FCommandLine::Get());
    In.FocusCarIndex = FocusCarIndex;

    const ATourDriver* FocusCar = GetFocusedCar();
    if (!FocusCar)
    {
        FocusCar = this;
    }
    if (CarTrackStates.IsValidIndex(FocusCarIndex))
    {
        In.FocusCarStationM = float(CarTrackStates[FocusCarIndex].StationM);
    }
    else if (Route.Length > 0.0 && IsValid(FocusCar))
    {
        const TourDrive::FProjection FocusProj = Route.Project3D(FocusCar->GetActorLocation(), FocusCar->LastRoadEdge);
        In.FocusCarStationM = float(FocusProj.Along * 0.01);
    }

    TourCircuitSignals::FCarSignalInput CarInputs[TourCircuitSignals::MaxTrackedCars];
    int32 NumCarInputs = 0;
    if (In.bMultiCarSession && !CarTrackStates.IsEmpty())
    {
        const bool bHasBrakePlan = SharedHighBrakePlan.IsValid();
        const int32 MaxCount = FMath::Min(CarTrackStates.Num(), TourCircuitSignals::MaxTrackedCars);
        for (int32 I = 0; I < MaxCount; ++I)
        {
            const TourRace::FCarTrackState& St = CarTrackStates[I];
            TourCircuitSignals::FCarSignalInput& CI = CarInputs[NumCarInputs++];
            CI.CarIndex = St.CarIndex;
            CI.StationM = float(St.StationM);
            CI.TotalProgressM = float(St.TotalProgressM);
            CI.SpeedMps = float(St.SpeedMps);
            CI.HalfLengthM = float(St.HalfLengthM);
            CI.LapsBehind = St.LapsBehind;
            CI.bRecovering = St.bRecovering;
            CI.bStartHold = St.bStartHold;
            CI.bFinishedRace = St.bFinishedRace;
            CI.bOnTimedFlyingLap = St.bOnTimedFlyingLap;
            CI.bIsHuman = St.bIsHuman;
            if (bHasBrakePlan)
            {
                CI.RefSpeedMps = float(SharedHighBrakePlan.SpeedAtCenterStationM(St.StationM));
                CI.RefAccelMps2 = float(SharedHighBrakePlan.AccelAtCenterStationM(St.StationM));
                CI.AbsCurvatureInvM = float(FMath::Abs(SharedHighBrakePlan.CurvatureAtCenterStationM(St.StationM)));
            }
        }
    }
    In.Cars = (NumCarInputs > 0) ? CarInputs : nullptr;
    In.NumCars = NumCarInputs;

    // Directly reuse Physics 1.6 FTourWeatherRuntimeTelemetry (WindWorldMps / WindSpeedMps / WindGustAlpha),
    // with fallback to UTourWeatherSubsystem::GetVisualState() during menu showcase or before first drive step.
    if (Instruments.Weather.bValid && !bMenu)
    {
        In.TrackWetness01 = Instruments.Weather.TrackWetness;
        In.WaterDepthMm = Instruments.Weather.WaterDepthMm;
        In.WindWorldMps = Instruments.Weather.WindWorldMps;
        In.WindSpeedMps = Instruments.Weather.WindSpeedMps;
        In.WindGustAlpha = Instruments.Weather.WindGustAlpha;
    }
    else if (const UWorld* WxWorld = GetWorld())
    {
        if (const UTourWeatherSubsystem* WxSub = WxWorld->GetSubsystem<UTourWeatherSubsystem>())
        {
            const TourWeather::FTourWeatherVisualState& WxVis = WxSub->GetVisualState();
            In.TrackWetness01 = WxVis.GlobalWetness;
            In.WaterDepthMm = WxVis.GlobalPuddleLevel * 2.5f;
            In.WindWorldMps = FVector2f(WxVis.WindVelocityMps.X, WxVis.WindVelocityMps.Y);
            In.WindSpeedMps = In.WindWorldMps.Size();
            In.WindGustAlpha = FMath::Clamp(WxVis.WindGustAlpha, 0.f, 1.f);
        }
        else if (Instruments.Weather.bValid)
        {
            In.TrackWetness01 = Instruments.Weather.TrackWetness;
            In.WaterDepthMm = Instruments.Weather.WaterDepthMm;
            In.WindWorldMps = Instruments.Weather.WindWorldMps;
            In.WindSpeedMps = Instruments.Weather.WindSpeedMps;
            In.WindGustAlpha = Instruments.Weather.WindGustAlpha;
        }
    }

    TourCircuitSignals::UpdateLiveSignals(LiveCircuitSignalState, In, LiveCircuitSignals);
    if (IsValid(Circuit))
    {
        Circuit->SyncLiveCircuitSignals(LiveCircuitSignals);
    }
}

void ATourDriver::Tick(float Dt)
{
    Super::Tick(Dt);
    auto PushBrakeDiscGlowTemps = [&]()
    {
        if (!Body) return;
        float DiscTempsC[4] = {};
        for (int32 WheelIdx = 0; WheelIdx < 4; ++WheelIdx)
        {
            const double SurfC = Powertrain.Wheel[WheelIdx].BrakeDiscSurfaceC;
            const double BulkC = Powertrain.Wheel[WheelIdx].DiscTempC;
            const double PeakC = FMath::Max(
                FMath::IsFinite(SurfC) ? SurfC : 0.0,
                FMath::IsFinite(BulkC) ? BulkC : 0.0);
            DiscTempsC[WheelIdx] = static_cast<float>(PeakC);
        }
        Body->SetBrakeDiscTempsC(DiscTempsC);
    };
    if (bParticipantCar)
    {
        if (GetWorld() && GetWorld()->IsPaused()) return;
        TickParticipantCar(Dt);
        PushBrakeDiscGlowTemps();
        return;
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (Replay) { Replay->Tick(Dt); return; }
#endif
    if (bMenu)
    {
        TickMenu(Dt);
        if (bMenu)
        {
            UpdateLiveCircuitSignals(Dt);
        }
        return;
    }
    if (MenuBgm)
    {
        UpdateMenuBgm(Dt);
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
    if (IsValid(Circuit))
        Circuit->SyncStartLights(StartSequence, /*bInMenuShowcase=*/false, /*bAllowInstantGreenPulse=*/!bStraight);
    if (RaceCars.Num() > 1) UpdateRaceSession(Dt, /*bAllowParallelDrivePrecompute=*/!bMenuBlocking);
    if (SettingsStatusUntil > 0.f && SettingsInputClock > double(SettingsStatusUntil))
    {
        SettingsStatus.Reset();
        SettingsStatusUntil = 0.f;
    }

    bool bReference = false, bKerbGrassPhotos = false, bCircuitPhotos = false;
    if (TickCaptureAndPhotoHooks(PC, Dt, bReference, bKerbGrassPhotos, bCircuitPhotos)) return;

    StepPrimaryVehicleDrive(PC, Dt, Live, bMenuBlocking, bReference, bKerbGrassPhotos, bCircuitPhotos);
    PushBrakeDiscGlowTemps();
    UpdateRaceFinishState(Dt);
    FastestLapToast.Step(bMenuBlocking ? 0.f : Dt);
    UpdateLiveCircuitSignals(bMenuBlocking ? 0.f : Dt);
    UpdateProximityRadar(Dt);
    if (PhysicsDebugState.bOpen)
    {
        TourPhysicsDebug::UpdateOverlayState(PhysicsDebugState, double(Dt), *this);
    }
    StepOfflineMovieAndAudioCapture(Dt);
}
