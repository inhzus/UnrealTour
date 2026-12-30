#include "../TourMode.h"
#include "../AI/SimAtlas/TourAIRacecraftDirector.h"
#include "TourModeInternal.h"
#include "../HUD/TourHudViewContracts.h"
#include "../Audio/TourAudioComponent.h"
#include "../Rendering/TourExhaustBackfire.h"
#include "../Rendering/TourLookDev.h"
#include "../Rendering/TourWeatherSubsystem.h"
#include "../Track/TourTrack.h"
#include "../Track/TourTrackWetness.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/TourAero.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "../Vehicle/Physics/TourSteering.h"
#include "Async/ParallelFor.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/BoxComponent.h"
#include "Components/DecalComponent.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/App.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

namespace TourModeRaceDetail
{
    // Wave 2.2C (C2): Deterministic ParallelFor AI toggle (1 = parallel EvaluateRacecraft + FRacingDriver::Drive,
    // 0 = single-threaded reference; bit-for-bit identical 64-bit DeterminismDigest across both paths).
    TAutoConsoleVariable<int32> CVarTourPerfParallelAi(
        TEXT("tour.Perf.ParallelAi"),
        1,
        TEXT("Enable deterministic ParallelFor evaluation of multi-car AI racecraft and FRacingDriver::Drive (0=sequential, 1=parallel)."),
        ECVF_Default);

    // [Real] m, minimum plausible CG-to-bumper overhang guard for AI multi-car spacing.
    inline constexpr double MinCarOverhangM = 1.20; // m

    // Read-only Step 13 MF6.2 3-zone tire thermal & wear extractor (zero physics mutations).
    TourAI::FAITireThermalSnapshot BuildTireThermalSnapshot(const ATourDriver* Car)
    {
        TourAI::FAITireThermalSnapshot Snap;
        if (!Car || !Car->bUltra || !Car->TireState.bThermal)
            return Snap;

        if (Car->TireState.bUseTireMF62)
        {
            const auto& FL = Car->TireState.Thermal3Zone[0];
            const auto& FR = Car->TireState.Thermal3Zone[1];
            const auto& RL = Car->TireState.Thermal3Zone[2];
            const auto& RR = Car->TireState.Thermal3Zone[3];
            Snap.FrontMeanTreadC = 0.5 * (FL.MeanTreadC() + FR.MeanTreadC());
            Snap.RearMeanTreadC  = 0.5 * (RL.MeanTreadC() + RR.MeanTreadC());
            Snap.FrontMaxFlashC  = FMath::Max(
                FMath::Max3(FL.FlashC[0], FL.FlashC[1], FL.FlashC[2]),
                FMath::Max3(FR.FlashC[0], FR.FlashC[1], FR.FlashC[2]));
            Snap.RearMaxFlashC   = FMath::Max(
                FMath::Max3(RL.FlashC[0], RL.FlashC[1], RL.FlashC[2]),
                FMath::Max3(RR.FlashC[0], RR.FlashC[1], RR.FlashC[2]));
            Snap.FrontPressureKPa = 0.5 * (FL.PressureKPa + FR.PressureKPa);
            Snap.RearPressureKPa  = 0.5 * (RL.PressureKPa + RR.PressureKPa);
            Snap.FrontWear = FMath::Clamp(0.5 * (Car->Powertrain.Wheel[0].Wear + Car->Powertrain.Wheel[1].Wear), 0.0, 1.0);
            Snap.RearWear  = FMath::Clamp(0.5 * (Car->Powertrain.Wheel[2].Wear + Car->Powertrain.Wheel[3].Wear), 0.0, 1.0);
            const double FrontWearScale = FMath::Min(
                TourTire::WearGripScale(Car->TireState.Tire[0], Car->TireState.Params),
                TourTire::WearGripScale(Car->TireState.Tire[1], Car->TireState.Params));
            const double RearWearScale = FMath::Min(
                TourTire::WearGripScale(Car->TireState.Tire[2], Car->TireState.Params),
                TourTire::WearGripScale(Car->TireState.Tire[3], Car->TireState.Params));
            Snap.FrontGripScale = FMath::Min(FL.EffectiveGripScale, FR.EffectiveGripScale) * FrontWearScale;
            Snap.RearGripScale  = FMath::Min(RL.EffectiveGripScale, RR.EffectiveGripScale) * RearWearScale;
            Snap.FrontBlister = FMath::Clamp(FMath::Max(FL.Blister, FR.Blister), 0.0, 1.0);
            Snap.RearBlister  = FMath::Clamp(FMath::Max(RL.Blister, RR.Blister), 0.0, 1.0);
            Snap.FrontZoneWearMax = FMath::Clamp(FMath::Max(
                FMath::Max3(FL.ZoneWear[0], FL.ZoneWear[1], FL.ZoneWear[2]),
                FMath::Max3(FR.ZoneWear[0], FR.ZoneWear[1], FR.ZoneWear[2])), 0.0, 1.0);
            Snap.RearZoneWearMax = FMath::Clamp(FMath::Max(
                FMath::Max3(RL.ZoneWear[0], RL.ZoneWear[1], RL.ZoneWear[2]),
                FMath::Max3(RR.ZoneWear[0], RR.ZoneWear[1], RR.ZoneWear[2])), 0.0, 1.0);
            Snap.bValid = FMath::IsFinite(Snap.FrontMaxFlashC) && FMath::IsFinite(Snap.RearMaxFlashC);
        }
        else
        {
            const auto& W = Car->Powertrain.Wheel;
            Snap.FrontMeanTreadC = 0.5 * (W[0].TempC + W[1].TempC);
            Snap.RearMeanTreadC  = 0.5 * (W[2].TempC + W[3].TempC);
            Snap.FrontMaxFlashC  = FMath::Max(W[0].TempC, W[1].TempC);
            Snap.RearMaxFlashC   = FMath::Max(W[2].TempC, W[3].TempC);
            Snap.FrontGripScale  = FMath::Min(W[0].MuScale, W[1].MuScale);
            Snap.RearGripScale   = FMath::Min(W[2].MuScale, W[3].MuScale);
            Snap.FrontPressureKPa = 0.5 * (W[0].TirePressureKPa + W[1].TirePressureKPa);
            Snap.RearPressureKPa  = 0.5 * (W[2].TirePressureKPa + W[3].TirePressureKPa);
            Snap.FrontWear = FMath::Clamp(0.5 * (W[0].Wear + W[1].Wear), 0.0, 1.0);
            Snap.RearWear  = FMath::Clamp(0.5 * (W[2].Wear + W[3].Wear), 0.0, 1.0);
            Snap.FrontBlister = 0.0;
            Snap.RearBlister  = 0.0;
            Snap.FrontZoneWearMax = Snap.FrontWear;
            Snap.RearZoneWearMax  = Snap.RearWear;
            Snap.bValid = (Snap.FrontGripScale > 0.1 && Snap.RearGripScale > 0.1);
        }
        return Snap;
    }

    inline uint64 Fnv1aMixInt64(uint64 Hash, int64 Value)
    {
        Hash ^= uint64(Value);
        Hash *= 1099511628211ULL;
        return Hash;
    }
}

void ATourDriver::InitParticipantCar(const TourRace::FGridSlotSpec& Slot,
    TSharedPtr<const FTourTiles> SharedTiles,
    const TourSettings::FTourSettings& SessionSettings,
    int32 SessionLapGoal, int32 SessionSpeedCap, bool /*bForceHighDiff*/,
    bool bDeferAiPlan)
{
    bParticipantCar = true;
    PrimaryActorTick.bTickEvenWhenPaused = false;
    bMenu = false;
    bAutoDrive = true;
    bRunning = false;
    bRecovering = bWrongWay = bInspect = false;
    Time = 0.;
    AutoLapGoal = SessionLapGoal;
    SpeedCap = SessionSpeedCap;
    Collisions = 0; CarContacts = 0; SevereCarCollisions = 0; LastCarContactTime = -10.;
    LastImpactAudioTime = -10.; LastGlobalImpactAudioTime = -10.; LastGlobalImpactIntensity = 0.f;
    LostContactFrames = 0; MaxDeviation = 0.; MaxEdgeExcursionCm = 0.; MaxAsphaltExcursionCm = 0.; bHasEdgeExcursionSample = false; PeakSpeed = 0.;
    PeakThrottle = PeakBrake = Leftmost = Rightmost = 0.f;
    LastProgress = StalledSeconds = 0.;
    LastRoadEdge = INDEX_NONE;
    LastKerb = 0.;
    LastSoundFrame = {};
    RacecraftMemory = {};
    AiRecoveryState.Reset();
    CurrentRacecraftState = TourRace::ERacecraftState::FreeAir;
    RaceStats.Reset();
    Settings = TourSettings::MakeAiParticipantSettings(SessionSettings);
    ActiveGridSlot = Slot;
    DriverIdentity = Slot.Identity;
    if (SessionOwner)
    {
        Circuit = SessionOwner->Circuit;
        Route = SessionOwner->Route;
        ActiveRaceMode = SessionOwner->ActiveRaceMode;
        Menu = SessionOwner->Menu;
        ActiveAtmosphere = SessionOwner->ActiveAtmosphere;
        SessionTireCompoundSetting = SessionOwner->SessionTireCompoundSetting;
        ActiveTireCompound = SessionOwner->ActiveTireCompound;
        SessionWeatherRate = SessionOwner->SessionWeatherRate;
        SessionWeatherSeed = SessionOwner->SessionWeatherSeed;
    }

    FWorldDelegates::OnWorldPostActorTick.AddUObject(this, &ATourDriver::PoseWheels);
    const FTransform SlotTx = TourRace::ComputeGridTransform(Route, ActiveGridSlot, TourModeInternal::GridOrigin.Z);
    SetActorLocationAndRotation(SlotTx.GetLocation(), SlotTx.GetRotation().Rotator(),
        false, nullptr, ETeleportType::TeleportPhysics);
    Chassis->SetPhysicsLinearVelocity(FVector::ZeroVector);
    Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
    Chassis->SetNotifyRigidBodyCollision(true);

    const TourMenu::FVehicleEntry& CarMenuEntry = TourModeInternal::FindMenuVehicleEntry(DriverIdentity.VehicleId, Menu);
    const TourVehicleRegistry::FVehicleEntry* RequestedCar = TourVehicleRegistry::Find(CarMenuEntry.RegistryId);
    Body = GetWorld()->SpawnActorDeferred<ATourCarBody>(ATourCarBody::StaticClass(), SlotTx, this);
    if (Body)
    {
        Body->SetRequestedVehicle(RequestedCar);
        Body->FinishSpawning(SlotTx);
        Body->AttachToActor(this, FAttachmentTransformRules::SnapToTargetNotIncludingScale);
    }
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
    const bool bLegacy = FParse::Param(FCommandLine::Get(), TEXT("TourLegacy"));
    bUltra = Body && (bGT3 || (!Body->IsKestrel() && !bLegacy));
    Instruments.ResetRun();
    Instruments.VehicleId = CarSpec.Model;
    Instruments.DisplayRedline = CarSpec.RedlineRpm;
    if (IsValid(Circuit))
    {
        const auto& ActiveDesc = Circuit->GetDescriptor();
        Instruments.ConfigureSectorFractions(ActiveDesc.SectorFractions[0], ActiveDesc.SectorFractions[1]);
    }
    LastSoundFrame = {};
    LastSoundFrame.Profile = TourSound::ToAudioVehicleProfile(CarSpec.AudioProfile);
    LastSoundFrame.RedlineRpm = Instruments.DisplayRedline;
    LastSoundFrame.Rpm = Instruments.Rpm;
    ConfigureChassisCollider(CarSpec);
    Powertrain = {};
    Battery = {};
    ApplyPhysicsSettings(false);
    TireState.DamageState.SetMode(static_cast<TourDamage::EDamageMode>(Settings.DamageMode));
    if (bGT3)
    {
        const auto& ActiveDesc = IsValid(Circuit)
            ? Circuit->GetDescriptor()
            : TourTrackRegistry::ById(ActiveTrackId());
        TireState.ApplyCircuitAeroAndBrakeDuct(ActiveDesc.DefaultAeroTrim, ActiveDesc.DefaultBrakeDuctOpening);
        TireState.AeroAirDensityKgM3 = TourAero::ComputeIsaAirDensityKgM3(
            ActiveDesc.AltitudeM, TourAero::AtmosphereConstants::SeaLevelTempC);
    }
    Chassis->SetMassOverrideInKg(NAME_None, bUltra ? TireState.Profile.MassKg : TourModeInternal::LegacyCarMassKg);
    if (bUltra) Chassis->SetLinearDamping(0.f);

    if (auto* Shadow = FTourLookDev::AttachCarGroundingShadow(Body.Get()))
    {
        const auto& Layout = Body->Layout();
        const double Stretch = Layout.Base() / KestrelLayout.Base();
        Shadow->SetRelativeScale3D(FVector(1., Layout.HalfTrack / KestrelLayout.HalfTrack, Stretch));
        Shadow->SetRelativeLocation(FVector((Layout.Front - Layout.Rear) * .5 - 3. * Stretch, 0., -50.));
    }

    if (bUltra && Circuit) ContactSim = MakeShared<FTourContactSim>(*this, MoveTemp(SharedTiles));
    Lap.ResetGridSlot(ActiveGridSlot.StationOffsetM * 100., Route.Length);
    TrackLimits.Reset();
    TrackLimitSteward.Reset(IsRaceCountingMode()
        ? TourRaceRules::EStewardRuleSet::RaceFiaA1
        : TourRaceRules::EStewardRuleSet::Qualifying);
    PrevStewardPos2D = FVector2D::ZeroVector;
    bHasPrevStewardPos2D = false;
    bCarFinishedRace = false;
    CarRawFinishTimeS = 0.0;
    PostFinishElapsedS = 0.0;

    if (!bDeferAiPlan)
    {
        FinalizeParticipantAiPlan();
    }
}

TourDrive::FVehicleEnvelope ATourDriver::BuildCurrentVehicleEnvelope() const
{
    TourDrive::FVehicleEnvelope CarEnv;
    if (bGT3) CarEnv.UseGT3(GripScale, TireState);
    else if (bUltra) CarEnv.UseUltra(GripScale, bPhysicsCompat, *Settings.BrakeMode);
    else CarEnv.Mass = TourModeInternal::LegacyCarMassKg;
    if (Chassis)
        CarEnv.HalfWidth = FMath::Max(CarEnv.HalfWidth, .01 * Chassis->GetScaledBoxExtent().Y);
    return CarEnv;
}

TourAI::FPhysics16LiveContext ATourDriver::BuildCurrentPhysics16Context() const
{
    TourAI::FPhysics16LiveContext Phys16;
    Phys16.bValid = true;
    if (bGT3 && !bStraight)
    {
        const TourTrackRegistry::FTourTrackDescriptor& TrackDesc = IsValid(Circuit)
            ? Circuit->GetDescriptor()
            : TourTrackRegistry::ById(ActiveTrackId());
        double AmbientTempC = TourAero::AtmosphereConstants::SeaLevelTempC;
        if (const UWorld* WxWorld = GetWorld())
        {
            if (const UTourWeatherSubsystem* WxSub = WxWorld->GetSubsystem<UTourWeatherSubsystem>())
            {
                const TourWeather::FTourWeatherVisualState& WxVis = WxSub->GetVisualState();
                Phys16.WindWorldMps = FVector2D(double(WxVis.WindVelocityMps.X), double(WxVis.WindVelocityMps.Y));
                if (FMath::IsFinite(WxVis.AmbientTempC) && WxVis.AmbientTempC > -40.f && WxVis.AmbientTempC < 65.f)
                {
                    AmbientTempC = double(WxVis.AmbientTempC);
                }
            }
        }
        Phys16.AirDensityKgM3 = TourAero::ComputeIsaAirDensityKgM3(TrackDesc.AltitudeM, AmbientTempC);
        const TourAero::FAeroMap AeroMap = TourAero::FAeroMap::ForVehicle(
            TireState.Profile, TireState.AeroTrimPackage, TireState.BrakeDuctOpening);
        Phys16.SideAreaM2 = AeroMap.SideArea;
        Phys16.SideForceCoeff = AeroMap.SideForceCoeff;
        const double CopFromFrontM = TireState.Profile.WheelbaseM * (1.0 - AeroMap.FrontBalance);
        Phys16.CpBehindCgM = FMath::Max(0.01, CopFromFrontM - TireState.Profile.CgFromFrontAxleM);
    }
    Phys16.DamageState = TireState.DamageState;
    Phys16.BrakeFadeScale = FMath::Clamp(Powertrain.BrakePadFadeMin, 0.45, 1.0);
    Phys16.LiveMassKg = TireState.FuelStint.bEnabled
        ? TireState.FuelStint.EffectiveMassKg
        : TireState.Profile.MassKg;
    if (TireState.bWheelDynamics)
    {
        for (int32 W = 0; W < 4; ++W) Phys16.WheelSlipRatio[W] = TireState.WheelSlipMeasured[W];
        Phys16.bHasWheelSlip = true;
    }
    return Phys16;
}

void ATourDriver::FinalizeParticipantAiPlan()
{
    const TourDrive::FVehicleEnvelope CarEnv = BuildCurrentVehicleEnvelope();
    const TourDrive::EAIDifficulty Diff = TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty);
    Racer.Emplace();
    Racer->SetSimAtlasEnabled(!FParse::Param(FCommandLine::Get(), TEXT("TourLegacyAI")));
    Racer->Plan(Route, CarEnv, SpeedCap, Diff, DriverIdentity.Personality, &DriverIdentity.DriverDNA);
    Racer->SetDriverCarIndex(DriverIdentity.CarIndex);

    UE_LOG(LogTemp, Display, TEXT("TOUR RACE participant car=%d grid=P%d driver=%s vehicle=%s paint=%s personality=%s archetype=%s vu=%.2f station=%.1f m lat=%.2f m"),
        DriverIdentity.CarIndex, DriverIdentity.GridSlot + 1, *DriverIdentity.DisplayName, *DriverIdentity.VehicleId,
        *DriverIdentity.PaintId, TourDrive::PersonalityName(DriverIdentity.Personality),
        TourAI::FDriverDNA::ArchetypeName(DriverIdentity.Archetype), DriverIdentity.DriverDNA.LineStyleVU,
        ActiveGridSlot.StationOffsetM, ActiveGridSlot.LateralOffsetM);
}

void ATourDriver::SpawnGridParticipants(const TArray<TourRace::FGridSlotSpec>& GridSpec)
{
    if (!GetWorld() || GridSpec.Num() <= 1) return;
    const TSharedPtr<const FTourTiles> SharedTiles = ContactSim ? ContactSim->GetTiles() : nullptr;
    const int32 AiCap = Settings.AiSpeedCapKph > 0 ? FMath::Clamp(Settings.AiSpeedCapKph, 100, 173) : 0;
    int32 ParsedCap = AiCap;
    if (FParse::Value(FCommandLine::Get(), TEXT("TourCap="), ParsedCap))
        ParsedCap = FMath::Max(100, ParsedCap);

    TArray<ATourDriver*> SpawnedCars;
    SpawnedCars.Reserve(GridSpec.Num() - 1);
    TArray<TourDrive::FRacingDriver::FPlanBatchRequest> PlanBatch;
    PlanBatch.Reserve(GridSpec.Num());
    const TourDrive::EAIDifficulty Diff = TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty);

    // Ensure Car 0 (Spectate pole car) also receives its exact 6-axis DriverDNA & V/Base/U line family!
    const bool bReplanCar0WithDNA = Racer.IsSet() && GridSpec.IsValidIndex(0)
        && GridSpec[0].Identity.Role == TourRace::ECarRole::AI;
    if (bReplanCar0WithDNA)
    {
        DriverIdentity.Archetype = GridSpec[0].Identity.Archetype;
        DriverIdentity.DriverDNA = GridSpec[0].Identity.DriverDNA;
        DriverIdentity.bCustomDriverDNA = GridSpec[0].Identity.bCustomDriverDNA;
        if (CarIdentities.IsValidIndex(0))
            CarIdentities[0] = DriverIdentity;

        TourDrive::FRacingDriver::FPlanBatchRequest Req0;
        Req0.Vehicle = Racer->Car;
        Req0.SpeedCapKph = double(ParsedCap);
        Req0.Difficulty = Diff;
        Req0.Personality = DriverIdentity.Personality;
        Req0.bUseDriverDNA = true;
        Req0.DriverDNA = DriverIdentity.DriverDNA;
        PlanBatch.Add(Req0);
    }

    for (int32 I = 1; I < GridSpec.Num(); ++I)
    {
        const FTransform SlotTx = TourRace::ComputeGridTransform(Route, GridSpec[I], TourModeInternal::GridOrigin.Z);
        FActorSpawnParameters Params;
        Params.Owner = this;
        Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
        ATourDriver* Car = GetWorld()->SpawnActorDeferred<ATourDriver>(ATourDriver::StaticClass(), SlotTx, this, nullptr,
            ESpawnActorCollisionHandlingMethod::AlwaysSpawn);
        if (!Car) continue;
        Car->bParticipantCar = true;
        Car->SessionOwner = this;
        Car->FinishSpawning(SlotTx);
        Car->AddTickPrerequisiteActor(this);
        Car->InitParticipantCar(GridSpec[I], SharedTiles, Settings, AutoLapGoal, ParsedCap, false, /*bDeferAiPlan=*/true);
        RaceCars.Add(Car);
        CarIdentities.Add(Car->DriverIdentity);
        SpawnedCars.Add(Car);

        TourDrive::FRacingDriver::FPlanBatchRequest Req;
        Req.Vehicle = Car->BuildCurrentVehicleEnvelope();
        Req.SpeedCapKph = double(ParsedCap);
        Req.Difficulty = Diff;
        Req.Personality = Car->DriverIdentity.Personality;
        Req.bUseDriverDNA = true;
        Req.DriverDNA = Car->DriverIdentity.DriverDNA;
        PlanBatch.Add(Req);
    }

    // Solve all unique uncached TUMFTM QP + V/Base/U line family + TourAICircuitTopology plans concurrently.
    TourDrive::FRacingDriver::PrewarmPlansBatch(Route, PlanBatch);
    if (bReplanCar0WithDNA && Racer)
    {
        Racer->Plan(Route, Racer->Car, ParsedCap, Diff, DriverIdentity.Personality, &DriverIdentity.DriverDNA);
        Racer->SetDriverCarIndex(DriverIdentity.CarIndex);
    }
    for (ATourDriver* Car : SpawnedCars)
    {
        if (IsValid(Car)) Car->FinalizeParticipantAiPlan();
    }

    // Measure actual grid-wide V/Base/U nominal cornering line spread across all spawned AI cars.
    double GridSpreadMaxM = 0.0;
    double GridSpreadMedM = 0.0;
    for (const ATourDriver* Car : RaceCars)
    {
        if (IsValid(Car) && Car->Racer)
        {
            GridSpreadMaxM = FMath::Max(GridSpreadMaxM, Car->Racer->LineFamilyCornerSpreadMaxM);
            GridSpreadMedM = FMath::Max(GridSpreadMedM, Car->Racer->LineFamilyCornerSpreadMedianM);
        }
    }
    RaceStats.LineFamilyCornerSpreadMaxM = GridSpreadMaxM;
    RaceStats.LineFamilyCornerSpreadMedianM = GridSpreadMedM;

    LeaderTimingHistory.Reset();
    RaceAwarenessTracker.Reset();
    FastestLapToast.Reset();
#if WITH_DEV_AUTOMATION_TESTS
    // AI 4.3 Wave 2 visual verification probes (strictly inactive unless explicit CLI flag is passed).
    if (!GIsEditor && Route.Length > 1000.0 && RaceCars.Num() >= 2)
    {
        auto PlaceCarRollingOnTrack = [&](ATourDriver* Car, double StationM, double LatM, double SpeedMps, int32 LapCountInit)
        {
            if (!IsValid(Car) || !Car->Chassis) return;
            const double AlongCm = FMath::Fmod(FMath::Fmod(StationM * 100.0, Route.Length) + Route.Length, Route.Length);
            const FVector2D Pt = Route.At(AlongCm);
            const FVector2D Fwd2 = (Route.At(AlongCm + 200.0) - Route.At(AlongCm - 200.0)).GetSafeNormal();
            const FVector2D Right2(-Fwd2.Y, Fwd2.X);
            const FVector2D Pos2 = Pt + Right2 * (LatM * 100.0);
            const double GroundZCm = Route.HasNonZeroElevation() ? Route.ElevationAt(AlongCm) : 0.0;
            const FVector SpawnPos(Pos2.X, Pos2.Y, GroundZCm + TourModeInternal::GridOrigin.Z);
            const FRotator SpawnRot(0.0, FMath::RadiansToDegrees(FMath::Atan2(Fwd2.Y, Fwd2.X)), 0.0);
            Car->SetActorLocationAndRotation(SpawnPos, SpawnRot, false, nullptr, ETeleportType::TeleportPhysics);
            Car->Chassis->SetPhysicsLinearVelocity(FVector(Fwd2.X * SpeedMps * 100.0, Fwd2.Y * SpeedMps * 100.0, 0.0));
            Car->Chassis->SetPhysicsAngularVelocityInRadians(FVector::ZeroVector);
            Car->LastRoadEdge = INDEX_NONE;
            Car->Lap.Count = LapCountInit;
            Car->Lap.Progress = AlongCm;
            Car->Lap.bValid = true;
            Car->Speed = SpeedMps * 3.6;
            if (Car->bGT3)
            {
                Car->TireState.Gear = (SpeedMps > 62.0) ? 5 : ((SpeedMps > 45.0) ? 4 : 3);
                Car->TireState.PendingGear = Car->TireState.Gear;
                Car->TireState.EngineRpm = 6200.0;
                const double WheelOmega = SpeedMps / FMath::Max(0.25, Car->TireState.Profile.WheelRadiusForCorner(2));
                for (int32 W = 0; W < 4; ++W) Car->TireState.WheelOmega[W] = WheelOmega;
            }
        };

        if (FParse::Param(FCommandLine::Get(), TEXT("TourBlueFlagProbe")))
        {
            // Hangar Straight (4100..4700 m on Silverstone GP) is arrow-straight with 580 m clear runway!
            const double PlanLat0 = RaceCars[0]->Racer ? RaceCars[0]->Racer->SamplePlannedLateralOffsetM(Route.SampleIndex(412000.0)) : 0.0;
            const double PlanLat1 = RaceCars[1]->Racer ? RaceCars[1]->Racer->SamplePlannedLateralOffsetM(Route.SampleIndex(417800.0)) : 0.0;
            if (RaceCars[1]->Racer)
            {
                RaceCars[1]->SpeedCap = 165;
                RaceCars[1]->Racer->Plan(Route, RaceCars[1]->Racer->Car, 165, TourDrive::EAIDifficulty::Low,
                    RaceCars[1]->DriverIdentity.Personality, &RaceCars[1]->DriverIdentity.DriverDNA);
                RaceCars[1]->Racer->SetDriverCarIndex(RaceCars[1]->DriverIdentity.CarIndex);
            }
            PlaceCarRollingOnTrack(RaceCars[0].Get(), 4120.0, PlanLat0, 232.0 / 3.6, 1); // Lead-lap car (Lap 1)
            PlaceCarRollingOnTrack(RaceCars[1].Get(), 4178.0, PlanLat1, 160.0 / 3.6, 0); // Lapped car (Lap 0, 1 lap down)
            UE_LOG(LogTemp, Display, TEXT("TOUR BLUEFLAG PROBE initialized: Car0(Lap1, 232kph @ 4120m) closing on Car1(Lap0, 160kph @ 4178m)"));
        }
        else if (FParse::Param(FCommandLine::Get(), TEXT("TourCooldownProbe")))
        {
            const double TrackLenM = Route.Length * 0.01;
            ActiveLapGoal = 1;
            for (int32 C = 0; C < RaceCars.Num(); ++C)
            {
                const double StartM = FMath::Fmod(TrackLenM - 55.0 - double(C) * 26.0 + TrackLenM, TrackLenM);
                const double LatOff = (C % 2 == 0) ? -1.4 : +1.4;
                PlaceCarRollingOnTrack(RaceCars[C].Get(), StartM, LatOff, 268.0 / 3.6, 0);
                RaceCars[C]->bCarFinishedRace = true;
                RaceCars[C]->PostFinishElapsedS = TourRace::FinishConstants::AiPostFinishDelayS + 0.8;
            }
            FinishPresentation.Phase = TourRace::EFinishPresentationPhase::CooldownSweep;
            FinishPresentation.ControlBlendToAi = 1.0f;
            FinishPresentation.CrossingRank = 1;
            UE_LOG(LogTemp, Display, TEXT("TOUR COOLDOWN PROBE initialized: %d cars at 268 kph approaching T1 in unified CooldownCruise"), RaceCars.Num());
        }
    }
#endif
    UpdateRaceSession(1.f / 60.f);
    int32 RequestedFocusCar = -1;
    if (FParse::Value(FCommandLine::Get(), TEXT("TourFocusCar="), RequestedFocusCar)
        && RaceCars.IsValidIndex(RequestedFocusCar) && IsValid(RaceCars[RequestedFocusCar]))
    {
        SetFocusCar(RequestedFocusCar, /*bManualOverride=*/false);
    }
    UE_LOG(LogTemp, Display, TEXT("TOUR RACE GRID ready mode=%s cars=%d lineSpreadMax=%.2fm lineSpreadMed=%.2fm"),
        *TourMenu::RaceModeId(ActiveRaceMode), RaceCars.Num(), GridSpreadMaxM, GridSpreadMedM);
}

void ATourDriver::DestroyGridParticipants()
{
    for (int32 I = 1; I < RaceCars.Num(); ++I)
    {
        if (ATourDriver* Car = RaceCars[I].Get())
        {
            if (IsValid(Car) && !Car->IsActorBeingDestroyed())
                Car->Destroy();
        }
    }
    RaceCars.Reset();
    CarIdentities.Reset();
    CarTrackStates.Reset();
    Standings.Reset();
    LeaderTimingHistory.Reset();
    RaceAwarenessTracker.Reset();
    FastestLapToast.Reset();
    FocusCarIndex = 0;
    LastAudioRivalIndices.Reset();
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
        if (Entry.CarIndex == CarIndex) return Entry.Rank;
    return 1;
}

void ATourDriver::SetFocusCar(int32 Index, bool bManualOverride)
{
    if (RaceCars.Num() <= 0) return;
    const int32 Clamped = TourMenu::WrapIndex(Index, RaceCars.Num());
    if (Clamped == FocusCarIndex) return;
    if (!IsValid(RaceCars[Clamped])) return;
    FocusCarIndex = Clamped;
    const FTourChaseCamera::EView PreservedView = Chase.View;
    Chase.Reset();
    Chase.View = PreservedView;
    if (bTvBroadcastCamera)
    {
        if (bManualOverride)
        {
            TvDirector.NotifyManualFocusOverride();
        }
        else
        {
            TvDirector.OnFocusCarChanged();
        }
        TvLosCheckAccumS = 0.0;
        bTvLastLosOccluded = false;
        TvAudioCutEnvelopeTimerS = 0.025;
    }
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
        if (PC->PlayerCameraManager)
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
    if (DriveSound) DriveSound->ResetDrive();
    LastAudioRivalIndices.Reset();
    if (ATourDriver* FocusMut = GetFocusedCarMutable())
        FocusMut->Instruments.ResetHudVisualHistory();
    ProximityRadar.Reset();
    const ATourDriver* Focus = GetFocusedCar();
    UE_LOG(LogTemp, Display, TEXT("TOUR SPECTATE focus car=%d/%d driver=%s personality=%s"),
        FocusCarIndex, RaceCars.Num(), *Focus->DriverIdentity.DisplayName,
        TourDrive::PersonalityName(Focus->DriverIdentity.Personality));
}

void ATourDriver::CycleFocusCar(int32 Delta)
{
    if (RaceCars.Num() <= 1 || Delta == 0) return;
    if (Standings.Num() == RaceCars.Num())
    {
        int32 CurrentRankIdx = INDEX_NONE;
        for (int32 I = 0; I < Standings.Num(); ++I)
        {
            if (Standings[I].CarIndex == FocusCarIndex)
            {
                CurrentRankIdx = I;
                break;
            }
        }
        if (CurrentRankIdx != INDEX_NONE)
        {
            const int32 NextRankIdx = TourMenu::WrapIndex(CurrentRankIdx + Delta, Standings.Num());
            SetFocusCar(Standings[NextRankIdx].CarIndex);
            return;
        }
    }
    SetFocusCar(FocusCarIndex + Delta);
}

void ATourDriver::UpdateRaceSession(float Dt, bool bAllowParallelDrivePrecompute)
{
    if (RaceCars.Num() <= 1 || Route.Length <= 0.) return;
    const double TrackLengthM = Route.Length * .01;
    const bool bStartHold = IsStartHoldActive();
    const double RaceElapsedS = GetRaceElapsedSeconds();
    CarTrackStates.SetNum(RaceCars.Num());
    TArray<int32> CarEdges;
    CarEdges.SetNumZeroed(RaceCars.Num());

    for (int32 I = 0; I < RaceCars.Num(); ++I)
    {
        ATourDriver* Car = RaceCars[I].Get();
        TourRace::FCarTrackState& St = CarTrackStates[I];
        St = {};
        St.CarIndex = I;
        if (!IsValid(Car) || !Car->Chassis) continue;
        const FVector Pos = Car->GetActorLocation();
        const FVector Vel = Car->Chassis->GetPhysicsLinearVelocity() * .01;
        const auto Proj = Route.Project3D(Pos, Car->LastRoadEdge);
        Car->LastRoadEdge = Proj.Edge;
        CarEdges[I] = Proj.Edge;
        St.StationM = Proj.Along * .01;
        St.LateralM = FVector2D::CrossProduct(Proj.Tangent, FVector2D(Pos) - Proj.Point) * .01;
        St.SpeedMps = FMath::Max(0., FVector2D(Vel) | Proj.Tangent);
        const double CarMassKg = Car->bUltra ? Car->TireState.Profile.MassKg : TourModeInternal::LegacyCarMassKg;
        const double RawAccelMps2 = (Car->Powertrain.AppliedDriveN - Car->Powertrain.BrakeN - Car->Powertrain.DragN) / FMath::Max(100., CarMassKg);
        St.AccelMps2 = RawAccelMps2;
        if (bStartHold || !Car->bHasSmoothedRaceAccel)
        {
            Car->SmoothedRaceAccelMps2 = bStartHold ? 0.0 : RawAccelMps2;
            Car->bHasSmoothedRaceAccel = !bStartHold;
        }
        else
        {
            // Pillar 1: Asymmetric 1st-order LPF on longitudinal acceleration (tau = 0.045 s on braking onset
            // for prompt pack-braking response, tau = 0.085 s on release/steady to reject ABS & shift noise).
            const double SafeStepDt = FMath::Max(1.e-4, double(Dt));
            const double TauS = (RawAccelMps2 < Car->SmoothedRaceAccelMps2 - 1.5) ? 0.045 : 0.085;
            const double AccAlpha = SafeStepDt / (TauS + SafeStepDt);
            Car->SmoothedRaceAccelMps2 = FMath::Lerp(Car->SmoothedRaceAccelMps2, RawAccelMps2, AccAlpha);
        }
        St.FilteredAccelMps2 = Car->SmoothedRaceAccelMps2;
        St.bHasFilteredAccel = true;
        St.GridLateralOffsetM = Car->ActiveGridSlot.LateralOffsetM;
        St.RaceElapsedS = RaceElapsedS;
        const FVector Ext = Car->Chassis->GetScaledBoxExtent() * .01;
        const TourCollisionModel::FChamferedHullSpec& HullSpec = Car->Vehicle().ChamferedHullSpec;
        const double FrontOhM = FMath::Max(TourModeRaceDetail::MinCarOverhangM, HullSpec.FrontNoseXCm * 0.01);
        const double RearOhM  = FMath::Max(TourModeRaceDetail::MinCarOverhangM, -HullSpec.RearTailXCm * 0.01);
        St.FrontOverhangM = FrontOhM;
        St.RearOverhangM = RearOhM;
        St.HalfLengthM = FMath::Max(1.8, 0.5 * (FrontOhM + RearOhM));
        St.HalfWidthM = FMath::Max(.85, Ext.Y);
        St.LapCount = Car->Lap.Count;
        St.LapGoal = Car->GetActiveLapGoal();
        St.LapProgressM = Car->Lap.Progress * .01;
        St.TotalProgressM = Car->Lap.Count * TrackLengthM + St.LapProgressM;
        St.TotalPenaltyS = Car->GetTotalPenaltySeconds();
        St.TrackLimitWarnings = Car->GetPenaltyLedger().WarningCount;
        const bool bInteractiveFinishSession = ShouldRunInteractiveFinishSequence() || IsFinishSequenceActive();
        St.bFinishedRace = Car->HasCarFinishedRace() && bInteractiveFinishSession;
        St.RawFinishTimeS = Car->GetCarRawFinishTimeS();
        St.BestCleanLapS = Car->Lap.Best;
        St.bLapValid = Car->Lap.bValid;
        St.bRecovering = Car->bRecovering;
        St.bStartHold = bStartHold;
        St.bHighDifficulty = (Car->Racer && Car->Racer->Difficulty == TourDrive::EAIDifficulty::High);
        St.DifficultyTier = Car->Racer
            ? uint8(Car->Racer->Difficulty)
            : uint8(TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty));
        St.bIsHuman = (Car->DriverIdentity.Role == TourRace::ECarRole::Human);
        // P1-03: Track Qualifying timed flying-lap status (AI out-lap / invalidated lap yields < 60 m to flying lap).
        if (ActiveRaceMode == TourMenu::ERaceMode::Qualifying)
        {
            const bool bCarCleanAndLive = Car->Lap.bValid && !Car->bRecovering && !Car->HasCarFinishedRace();
            St.bOnTimedFlyingLap = St.bIsHuman
                ? (bCarCleanAndLive && (Car->Lap.Count >= 1 || Car->Lap.Progress > 0.0))
                : (bCarCleanAndLive && (Car->Lap.Count >= 1));
        }
        else
        {
            St.bOnTimedFlyingLap = true;
        }
        St.VehicleId = Car->Vehicle().Model;
        St.bHasVehicleId = true;
        St.RacecraftState = bStartHold ? TourRace::ERacecraftState::FreeAir : Car->CurrentRacecraftState;
        St.Thermal = TourModeRaceDetail::BuildTireThermalSnapshot(Car);
        if (Car->Racer)
        {
            Car->Racer->SetThermalSnapshot(St.Thermal);
        }
    }

    TourRace::ComputeStandings(CarTrackStates, CarIdentities, Standings, TrackLengthM, &LeaderTimingHistory);
    {
        int32 NewFlCarIdx = INDEX_NONE;
        double NewFlTimeS = 0.0;
        TourRace::UpdateLiveRaceAwareness(
            RaceAwarenessTracker, Standings, double(Dt), bStartHold, NewFlCarIdx, NewFlTimeS);
        for (int32 I = 0; I < RaceCars.Num(); ++I)
        {
            if (const ATourDriver* Car = RaceCars[I].Get())
            {
                const TourUI::FContinuousDeltaSnapshot DeltaSnap = TourUI::GetContinuousDeltaSnapshot(Car->Instruments);
                TourRace::UpdateSessionBestSectors(RaceAwarenessTracker, I, DeltaSnap.BestSectorS);
            }
        }
        if (NewFlCarIdx != INDEX_NONE && NewFlTimeS > 1.0 && ActiveRaceMode != TourMenu::ERaceMode::Qualifying)
        {
            FString HolderCode;
            if (CarIdentities.IsValidIndex(NewFlCarIdx))
            {
                HolderCode = TourHudLayout::FormatStandingsDriverCode(CarIdentities[NewFlCarIdx]);
            }
            FastestLapToast.Trigger(NewFlCarIdx, HolderCode, NewFlTimeS);
        }
    }
    // AI 4.3 Wave 2 (P1-02): Propagate exact live LapsBehind from Standings back into FCarTrackState!
    for (const TourRace::FCarStanding& Row : Standings)
    {
        if (CarTrackStates.IsValidIndex(Row.CarIndex))
        {
            CarTrackStates[Row.CarIndex].LapsBehind = Row.LapsBehind;
        }
    }

    // Wave 2B: Snapshot read-only 2048x64 track wetness & dynamic dry-line field ONCE per multi-car tick
    // so every car's FRacingDriver & BuildTrackPreviewView shares one lock-free zero-alloc view!
    const TSharedPtr<const TourWetness::FTourWetnessSnapshot> RaceWetSnap =
        IsValid(Circuit) ? Circuit->GetWetnessSnapshot() : nullptr;
    TourWetness::FTrackWetnessFieldView RaceWetView;
    if (RaceWetSnap.IsValid() && RaceWetSnap->IsWetActive())
    {
        RaceWetView.Snapshot = RaceWetSnap.Get();
        RaceWetView.DefaultHalfWidthM = Route.HalfWidth * 0.01;
        RaceWetView.GlobalRainIntensity = FMath::Clamp(double(RaceWetSnap->Env.RainRateMmPerHr) / 14.0, 0.0, 1.0);
        RaceWetView.MeanTrackWetness = (Circuit->GetWetnessSim() != nullptr)
            ? FMath::Clamp(double(Circuit->GetWetnessSim()->GetMeanSurfaceWetness()), 0.0, 1.0)
            : FMath::Clamp(double(Instruments.Weather.TrackWetness), 0.0, 1.0);
        if (const UWorld* WxWorld = GetWorld())
        {
            if (const UTourWeatherSubsystem* WxSub = WxWorld->GetSubsystem<UTourWeatherSubsystem>())
            {
                RaceWetView.GlobalRainIntensity = FMath::Clamp(double(WxSub->GetVisualState().RainIntensity), 0.0, 1.0);
            }
        }
        RaceWetView.bWetActive = true;
    }

    const double AiEvalStartS = FPlatformTime::Seconds();
    const int32 NumRaceCars = RaceCars.Num();
    const bool bUseParallelAi = (TourModeRaceDetail::CVarTourPerfParallelAi.GetValueOnGameThread() != 0) && (NumRaceCars > 1);

    // Stage A: Snapshot read-only CarTrackStates + RaceWetView -> ParallelFor EvaluateRacecraft
    // (each worker mutates only its own RacecraftMemory and writes to EvalOut[I]) -> sequential apply.
    struct FRacecraftEvalOut
    {
        bool bEvaluated = false;
        TourRace::FRacecraftDecision Decision;
        bool bHasCloseRearThreat = false;
        bool bHasCloseRival25m = false;
        double RearThreatLatM = 0.0;
        bool bStraightApproach = false;
    };
    TArray<FRacecraftEvalOut, TInlineAllocator<16>> EvalOuts;
    EvalOuts.SetNum(NumRaceCars);

    for (int32 I = 0; I < NumRaceCars; ++I)
    {
        ATourDriver* Car = RaceCars[I].Get();
        if (!IsValid(Car) || !Car->Racer) continue;
        Car->PrecomputedAiDrive.bValid = false;
        Car->Racer->SetWetnessField(RaceWetView);
        if (bStartHold)
        {
            Car->Racer->ResetForStandingStart();
            Car->RacecraftMemory = {};
            Car->CurrentRacecraftState = TourRace::ERacecraftState::FreeAir;
            CarTrackStates[I].RacecraftState = TourRace::ERacecraftState::FreeAir;
        }
    }

    if (!bStartHold)
    {
        auto EvalCarRacecraft = [&](int32 I)
        {
            ATourDriver* Car = RaceCars[I].Get();
            if (!IsValid(Car) || !Car->Racer) return;
            const int32 Edge = CarEdges[I];
            const double PlanLatM = Car->Racer->SamplePlannedLateralOffsetM(Edge);
            const double HalfWM = Car->Racer->SampleHalfWidthM(Edge);
            // Look ahead across 0..85 m (extending to 125 m above 180 km/h) so high-speed S-chicanes
            // like Maggotts-Becketts or Eau Rouge are anticipated before committing a late pass.
            double UpcomingK = 0.;
            for (double DistM : {0., 25., 55., 85.})
            {
                const double K = Car->Racer->SampleSignedCurvatureAhead(Edge, DistM);
                if (FMath::Abs(K) > FMath::Abs(UpcomingK)) UpcomingK = K;
            }
            if (CarTrackStates[I].SpeedMps > 50.0)
            {
                const double KFar = Car->Racer->SampleSignedCurvatureAhead(Edge, 125.);
                if (FMath::Abs(KFar) > FMath::Abs(UpcomingK)) UpcomingK = KFar;
            }
            if (CarTrackStates[I].SpeedMps > 58.0)
            {
                const double KFast = Car->Racer->SampleSignedCurvatureAhead(Edge, 165.);
                if (FMath::Abs(KFast) > FMath::Abs(UpcomingK)) UpcomingK = KFast;
            }
            const TourAI::FTrackPreviewView Preview = Car->Racer->BuildTrackPreviewView(
                TrackLengthM, HalfWM, PlanLatM, UpcomingK, CarTrackStates[I].SpeedMps);
            FRacecraftEvalOut& Out = EvalOuts[I];
            Out.Decision = Car->Racer->IsSimAtlasActive()
                ? TourAI::FTourAIRacecraftDirector::Evaluate(
                    CarTrackStates[I], CarTrackStates, Car->Racer->SimAtlas, TrackLengthM, HalfWM, PlanLatM, UpcomingK,
                    Car->Racer->PersonalityProfile, Dt, Car->RacecraftMemory, &Preview, &Car->Racer->DriverDNA)
                : TourRace::EvaluateRacecraft(
                    CarTrackStates[I], CarTrackStates, TrackLengthM, HalfWM, PlanLatM, UpcomingK,
                    Car->Racer->PersonalityProfile, Dt, Car->RacecraftMemory, &Preview, &Car->Racer->DriverDNA);

            bool bHasCloseRearThreat = false;
            bool bHasCloseRival25m = false;
            double RearThreatLatM = CarTrackStates[I].LateralM;
            double BestRearGapM = 20.0;
            for (int32 J = 0; J < CarTrackStates.Num(); ++J)
            {
                if (J == I) continue;
                const double Ds = TourRace::WrapStationDeltaM(CarTrackStates[I].StationM, CarTrackStates[J].StationM, TrackLengthM);
                const double CombLenM = TourAI::CombinedLongitudinalExtentM(
                    CarTrackStates[I].EffectiveFrontOverhangM(), CarTrackStates[I].EffectiveRearOverhangM(),
                    CarTrackStates[J].EffectiveFrontOverhangM(), CarTrackStates[J].EffectiveRearOverhangM(), Ds);
                const double GapM = FMath::Abs(Ds) - CombLenM;
                if (GapM <= 25.0)
                {
                    bHasCloseRival25m = true;
                }
                if (Ds < 0.0)
                {
                    if (GapM >= 0.0 && GapM < BestRearGapM)
                    {
                        BestRearGapM = GapM;
                        bHasCloseRearThreat = true;
                        RearThreatLatM = CarTrackStates[J].LateralM;
                    }
                }
            }
            Out.bHasCloseRearThreat = bHasCloseRearThreat;
            Out.bHasCloseRival25m = bHasCloseRival25m;
            Out.RearThreatLatM = RearThreatLatM;
            Out.bStraightApproach = FMath::Abs(Car->Racer->SampleSignedCurvatureAhead(Edge, 0.0)) < 0.0055
                && FMath::Abs(Car->Racer->SampleSignedCurvatureAhead(Edge, 35.0)) < 0.0085;
            Out.bEvaluated = true;
        };

        if (bUseParallelAi)
        {
            ParallelFor(NumRaceCars, EvalCarRacecraft, EParallelForFlags::Unbalanced);
        }
        else
        {
            for (int32 I = 0; I < NumRaceCars; ++I)
            {
                EvalCarRacecraft(I);
            }
        }

        // Sequential deterministic apply in exact CarIndex order.
        for (int32 I = 0; I < NumRaceCars; ++I)
        {
            if (!EvalOuts[I].bEvaluated) continue;
            ATourDriver* Car = RaceCars[I].Get();
            const FRacecraftEvalOut& Out = EvalOuts[I];
            Car->Racer->SetRacecraftInput(Out.Decision.DriverInput);
            Car->CurrentRacecraftState = Out.Decision.State;
            CarTrackStates[I].RacecraftState = Out.Decision.State;
            Car->RaceStats.RecordRacecraftDecision(Dt, Out.Decision, GetCarRank(I), CarTrackStates[I].TotalProgressM,
                CarTrackStates[I].LateralM, CarTrackStates[I].AccelMps2, Out.bHasCloseRearThreat, Out.RearThreatLatM,
                &Car->RacecraftMemory.PressureState, &CarTrackStates[I].Thermal,
                Out.bHasCloseRival25m, Out.bStraightApproach);
        }

        // Stage B (Wave 2.2C C2): Pre-evaluate pure value-type FRacingDriver::Drive() in ParallelFor
        // across all eligible AI cars (using exact read-only snapshots identical to TickParticipantCar /
        // StepPrimaryVehicleDrive; consumed sequentially in CarIndex order with 0-ULP DeterminismDigest parity).
        if (bAllowParallelDrivePrecompute && bUseParallelAi && Dt > 0.f)
        {
            struct FAiDriveJob
            {
                bool bRun = false;
                ATourDriver* Car = nullptr;
                int32 RoadEdge = INDEX_NONE;
                FVector Position = FVector::ZeroVector;
                FVector Forward = FVector::ForwardVector;
                FVector Velocity = FVector::ZeroVector;
                double YawRate = 0.0;
                double PreviousSlip = 0.0;
                double Rear = 0.0;
                double Wheelbase = 0.0;
                float Limit = 0.0f;
                bool bShiftActive = false;
                float OutInput = 0.f;
                float OutPedal = 0.f;
                float OutBrake = 0.f;
                double OutTargetSpeed = 0.0;
            };

            TArray<FAiDriveJob, TInlineAllocator<16>> DriveJobs;
            DriveJobs.SetNum(NumRaceCars);
            int32 EligibleJobs = 0;

            const TourStart::FTourStartSequenceState& StartStateRef = GetStartSequence();
            for (int32 I = 0; I < NumRaceCars; ++I)
            {
                ATourDriver* Car = RaceCars[I].Get();
                if (!IsValid(Car) || !Car->Body || !Car->Chassis || !Car->Racer) continue;
                if (I == 0)
                {
                    if (!bAutoDrive || bStraight || bTest || bProbe || bLapTest || bPhoto) continue;
                }
                else
                {
                    if (Car->bRecovering || !Car->Lap.bValid || FMath::Abs(CarTrackStates[I].LateralM) > 18.0) continue;
                }

                double PlayerGapAheadM = 0.0;
                if (I > 0 && Car->ActiveGridSlot.ReleaseDelayS > 0.0 && Route.Length > 100.0)
                {
                    const double PlayerTotalM = double(Lap.Count) * TrackLengthM + Lap.Progress * 0.01;
                    const double MyTotalM = double(Car->Lap.Count) * TrackLengthM + Car->Lap.Progress * 0.01;
                    PlayerGapAheadM = FMath::Max(0.0, PlayerTotalM - MyTotalM);
                }
                const bool bCarStaggeredHold = TourRace::IsCarStaggeredLaunchHoldActive(
                    StartStateRef.IsHoldActive(),
                    StartStateRef.bEnabled,
                    StartStateRef.RaceElapsedS,
                    I == 0 ? 0.0 : Car->ActiveGridSlot.ReleaseDelayS,
                    PlayerGapAheadM,
                    I == 0 ? bAutoDrive : true,
                    true,
                    Car->Racer->Difficulty,
                    Car->DriverIdentity.CarIndex,
                    Car->DriverIdentity.DriverDNA);
                if (bCarStaggeredHold) continue;

                const FTransform CarXf = Car->GetActorTransform();
                const FVector CarPos = CarXf.GetLocation();
                const FVector CarFwd = Car->GetActorForwardVector();
                const FVector CarVel = Car->Chassis->GetPhysicsLinearVelocity() * .01;
                const double CarYawRate = Car->Chassis->GetPhysicsAngularVelocityInRadians().Z;
                const double CarSpeedKph = CarVel.Size2D() * 3.6;
                const auto& CarSpec = Car->Vehicle();
                const double MaxLockDeg = CarSpec.SteerMaxLockDeg;
                const double PeakAlphaDeg = FMath::RadiansToDegrees(Car->TireState.Params.PeakSlipAngle);
                const double EstMaxLatMps2 = CarSpec.EstMaxLatG * 9.81;
                float CarLimit = 33.f;
                if (I == 0 && Car->bGT3 && Car->bUltra && !Car->bPhysicsCompat && !bProbe)
                {
                    // Match StepPrimaryVehicleDrive live-grip steering envelope for Car 0 (0-ULP parity).
                    const double SteerSideslipRad = FMath::Atan2(CarVel | Car->GetActorRightVector(),
                        FMath::Max(1., FMath::Abs(CarVel | CarFwd.GetSafeNormal2D())));
                    const double FrontWet = 0.5 * (
                        (Car->TireState.BrakeSurfaceState.LastUsedWet[0].bValid ? Car->TireState.BrakeSurfaceState.LastUsedWet[0].SurfaceWetness : 0.0) +
                        (Car->TireState.BrakeSurfaceState.LastUsedWet[1].bValid ? Car->TireState.BrakeSurfaceState.LastUsedWet[1].SurfaceWetness : 0.0));
                    const double LiveFrontAlphaDeg = 0.5 * (Car->Powertrain.Wheel[0].EffectiveAlphaPeakDeg + Car->Powertrain.Wheel[1].EffectiveAlphaPeakDeg);
                    const double LiveFrontMuY = (Car->Powertrain.Wheel[0].MuY > 0.0 && Car->Powertrain.Wheel[1].MuY > 0.0)
                        ? (0.5 * (Car->Powertrain.Wheel[0].MuY + Car->Powertrain.Wheel[1].MuY))
                        : FMath::Max(Car->Powertrain.Wheel[0].MuY, Car->Powertrain.Wheel[1].MuY);
                    const double LiveFrontHydro = FMath::Max(Car->Powertrain.Wheel[0].HydroplaneFactor, Car->Powertrain.Wheel[1].HydroplaneFactor);
                    const double TrimClAScale = TourAero::GetGt3AeroTrim(Car->TireState.AeroTrimPackage).ClAScale;
                    const double DmgDfScale = Car->TireState.DamageState.IsActive()
                        ? (0.5 * (Car->TireState.DamageState.FrontDownforceScale() + Car->TireState.DamageState.RearDownforceScale()))
                        : 1.0;
                    const double EffMassKg = Car->TireState.FuelStint.bEnabled
                        ? Car->TireState.FuelStint.EffectiveMassKg
                        : Car->TireState.Profile.MassKg;
                    const TourSteering::FLiveSteerEnvelopeInput EnvIn = TourSteering::BuildGt3LiveSteerEnvelopeInput(
                        CarVel.Size2D(), Car->TireState.Profile.WheelbaseM, MaxLockDeg, PeakAlphaDeg,
                        LiveFrontAlphaDeg, LiveFrontMuY, LiveFrontHydro, double(Car->GripScale), FrontWet,
                        EffMassKg, Car->TireState.AeroAirDensityKgM3, CarSpec.BaseClA, TrimClAScale,
                        Car->TireState.AeroDraft, TourAero::Gt3DraftingFrontDownforceLoss, DmgDfScale,
                        double(Car->SteeringInput), CarYawRate, SteerSideslipRad);
                    CarLimit = float(TourSteering::LiveGripSteerEnvelopeDeg(EnvIn));
                }
                else
                {
                    CarLimit = (Car->bUltra && !Car->bPhysicsCompat && !(I == 0 && bProbe))
                        ? float(TourSteering::PhysicalSteerLimitDeg(CarVel.Size2D(),
                            Car->bGT3 ? Car->TireState.Profile.WheelbaseM : 3.0, MaxLockDeg, PeakAlphaDeg, EstMaxLatMps2))
                        : FMath::Clamp(33.0 / (1.f + .00053f * CarSpeedKph * CarSpeedKph), Car->bUltra ? .35 : 3., 33.0);
                }

                if (Car->bUltra && !Car->bGT3)
                {
                    Car->Racer->Car.AvailableDCWatts = Car->Battery.AvailableW(Dt);
                    Car->Racer->SetPowerBudget(Car->Battery.AvailableW(1.0));
                }
                double CarGravelFrac = 0.0;
                if (Car->ContactSim)
                {
                    for (int32 W = 0; W < 4; ++W)
                        CarGravelFrac = FMath::Max(CarGravelFrac, Car->ContactSim->PatchInfo[W].GravelFraction);
                }
                Car->Racer->SetSurfaceFeedback(CarGravelFrac, Car->Powertrain.MaxTireDebris);
                Car->Racer->SetPhysics16Context(Car->BuildCurrentPhysics16Context());

                const auto& CarLayout = Car->Body->Layout();
                FAiDriveJob& Job = DriveJobs[I];
                Job.bRun = true;
                Job.Car = Car;
                Job.RoadEdge = CarEdges[I];
                Job.Position = CarPos;
                Job.Forward = CarFwd;
                Job.Velocity = CarVel;
                Job.YawRate = CarYawRate;
                Job.PreviousSlip = Car->PreviousSlip;
                Job.Rear = CarLayout.Rear;
                Job.Wheelbase = CarLayout.Base();
                Job.Limit = CarLimit;
                Job.bShiftActive = Car->bGT3 && (Car->TireState.ShiftBlipTimer > 0. || Car->TireState.ShiftEngageTimer > 0.);
                ++EligibleJobs;
            }

            if (EligibleJobs > 1)
            {
                ParallelFor(NumRaceCars, [&](int32 I)
                {
                    FAiDriveJob& Job = DriveJobs[I];
                    if (!Job.bRun) return;
                    Job.Car->Racer->Drive(
                        Dt, Job.RoadEdge, FVector2D(Job.Position), FVector2D(Job.Forward), FVector2D(Job.Velocity),
                        Job.YawRate, Job.PreviousSlip, Job.Rear, Job.Wheelbase, Job.Limit,
                        Job.OutInput, Job.OutPedal, Job.OutBrake, Job.OutTargetSpeed, Job.bShiftActive, Job.Position.Z);
                }, EParallelForFlags::Unbalanced);

                const uint64 CurFrame = GFrameCounter;
                for (int32 I = 0; I < NumRaceCars; ++I)
                {
                    const FAiDriveJob& Job = DriveJobs[I];
                    if (!Job.bRun) continue;
                    FPrecomputedAiDrive& Out = Job.Car->PrecomputedAiDrive;
                    Out.bValid = true;
                    Out.FrameCounter = CurFrame;
                    Out.Dt = Dt;
                    Out.RoadEdge = Job.RoadEdge;
                    Out.Limit = Job.Limit;
                    Out.bShiftActive = Job.bShiftActive;
                    Out.Input = Job.OutInput;
                    Out.Pedal = Job.OutPedal;
                    Out.Brake = Job.OutBrake;
                    Out.TargetSpeed = Job.OutTargetSpeed;
                }
            }
        }
    }
    const double AiEvalElapsedMs = (FPlatformTime::Seconds() - AiEvalStartS) * 1000.0;
    if (!bStartHold)
    {
        RaceStats.RecordPackTick(CarTrackStates, TrackLengthM, AiEvalElapsedMs, &Standings, &LeaderTimingHistory);
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (!GIsEditor && !bStartHold)
    {
        static double LastProbeLogS = -1.0;
        const bool bBlueProbe = FParse::Param(FCommandLine::Get(), TEXT("TourBlueFlagProbe"));
        const bool bCoolProbe = FParse::Param(FCommandLine::Get(), TEXT("TourCooldownProbe"));
        if ((bBlueProbe || bCoolProbe) && (RaceElapsedS - LastProbeLogS >= 0.24 || LastProbeLogS < 0.0))
        {
            LastProbeLogS = RaceElapsedS;
            if (bBlueProbe && CarTrackStates.Num() >= 2 && IsValid(RaceCars[0]) && IsValid(RaceCars[1]))
            {
                const double Ds = TourRace::WrapStationDeltaM(CarTrackStates[0].StationM, CarTrackStates[1].StationM, TrackLengthM);
                const int32 Mode1 = (RaceCars[1]->Racer)
                    ? int32(RaceCars[1]->CurrentRacecraftState) : 0;
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR BLUEFLAG PROBE t=%.2f c0S=%.1f c0Kph=%.1f c0Lat=%.2f c1S=%.1f c1Kph=%.1f c1Lat=%.2f ds=%.1f c1State=%d c1LapsBehind=%d"),
                    RaceElapsedS, CarTrackStates[0].StationM, CarTrackStates[0].SpeedMps * 3.6, CarTrackStates[0].LateralM,
                    CarTrackStates[1].StationM, CarTrackStates[1].SpeedMps * 3.6, CarTrackStates[1].LateralM,
                    Ds, Mode1, CarTrackStates[1].LapsBehind);
            }
            if (bCoolProbe && CarTrackStates.Num() >= 2 && IsValid(RaceCars[0]) && IsValid(RaceCars[1]))
            {
                UE_LOG(LogTemp, Display,
                    TEXT("TOUR COOLDOWN PROBE t=%.2f c0S=%.1f c0Kph=%.1f c0Brk=%.2f c0Thr=%.2f c1S=%.1f c1Kph=%.1f c1Brk=%.2f"),
                    RaceElapsedS, CarTrackStates[0].StationM, CarTrackStates[0].SpeedMps * 3.6,
                    RaceCars[0]->BrakeInput, RaceCars[0]->ThrottleInput,
                    CarTrackStates[1].StationM, CarTrackStates[1].SpeedMps * 3.6, RaceCars[1]->BrakeInput);
            }
        }
        double ProbeMaxSec = 0.0;
        if (FParse::Value(FCommandLine::Get(), TEXT("TourProbeMaxSec="), ProbeMaxSec) && ProbeMaxSec > 0.5
            && FMath::Max(RaceElapsedS, Time) >= ProbeMaxSec)
        {
            UE_LOG(LogTemp, Display, TEXT("TOUR PROBE COMPLETE elapsed=%.2fs time=%.2fs"), RaceElapsedS, Time);
            FPlatformMisc::RequestExitWithStatus(false, 0);
        }
    }
#endif
}

bool ATourDriver::ShouldRunInteractiveFinishSequence() const
{
    TourRace::FFinishSequenceGuardInput Guard;
    Guard.bParticipantCar = bParticipantCar;
    Guard.bMenu = bMenu;
    Guard.bStraight = bStraight;
    Guard.RouteLengthCm = Route.Length;
    Guard.ActiveLapGoal = ActiveLapGoal;
    Guard.AutoLapGoal = AutoLapGoal;
    Guard.bUsesFiniteLaps = TourMenu::UsesFiniteLaps(ActiveRaceMode);
    Guard.bTest = bTest;
    Guard.bProbe = bProbe;
    Guard.bLapTest = bLapTest;
    Guard.bPhoto = bPhoto;
    Guard.bStraightTest = bStraightTest;
    Guard.bNullRHI = GUsingNullRHI;
    Guard.bAutomationTesting = GIsAutomationTesting;
    Guard.bUnattended = FApp::IsUnattended();
    Guard.bSkipFinishCinematicsCli = FParse::Param(FCommandLine::Get(), TEXT("TourSkipFinishCinematics"));
    return TourRace::ShouldRunInteractiveFinishSequence(Guard);
}

void ATourDriver::EmitFinishReplayEvent(
    TourReplay::EFinishReplayEventKind Kind,
    int32 CarIndex,
    int32 Rank,
    double RawFinishTimeS,
    double SpeedKph)
{
    TourReplay::FFinishReplayEvent Ev;
    Ev.TimestampS = GetRaceElapsedSeconds();
    Ev.Kind = Kind;
    Ev.Phase = FinishPresentation.Phase;
    Ev.CarIndex = CarIndex;
    Ev.Rank = Rank;
    Ev.RawFinishTimeS = RawFinishTimeS;
    Ev.SpeedKph = SpeedKph;
    FinishReplaySnapshot.RecordEvent(Ev);
    if (ReplayFinishHook)
    {
        ReplayFinishHook->OnFinishReplayEvent(Ev, FinishReplaySnapshot);
    }
}

void ATourDriver::RecordFinishReplayPoseSample()
{
    const ATourDriver* Focus = GetFocusedCar();
    if (!IsValid(Focus)) Focus = this;
    TourReplay::FFinishReplayPoseSample Sample;
    Sample.TimestampS = GetRaceElapsedSeconds();
    Sample.PositionCm = Focus->GetActorLocation();
    Sample.Rotation = Focus->GetActorRotation();
    Sample.VelocityMps = Focus->Chassis ? (Focus->Chassis->GetPhysicsLinearVelocity() * 0.01) : FVector::ZeroVector;
    Sample.SpeedKph = Focus->Speed;
    Sample.EngineRpm = Focus->Instruments.Rpm;
    Sample.Gear = Focus->Instruments.Gear;
    Sample.Throttle = Focus->ThrottleInput;
    Sample.Brake = Focus->BrakeInput;
    Sample.SteerDeg = Focus->Steer;
    Sample.Phase = FinishPresentation.Phase;
    FinishReplaySnapshot.RecordPose(Sample);
    if (ReplayFinishHook)
    {
        ReplayFinishHook->OnFinishReplayPose(Sample);
    }
}

void ATourDriver::ResetFinishPresentationState(bool bRestoreCameraView)
{
    if (FinishPresentation.IsActive() || FinishReplaySnapshot.bHasCrossing)
    {
        EmitFinishReplayEvent(TourReplay::EFinishReplayEventKind::SessionReset,
            FocusCarIndex, 1, 0.0, Speed);
    }
    FinishPresentation.Reset();
    QualifyingPbBanner.Reset();
    FinishReplaySnapshot.Reset();
    bPendingFinishSkip = false;
    RaceFinishPhase = TourRace::ERaceFinishPhase::Racing;
    CheckeredBannerElapsedS = 0.0;
    CheckeredBannerRank = 1;
    FinalResults.Reset();
    bFinalLapTriggered = false;
    FinalLapBannerRemainingS = 0.0;
    RaceResultsFocusIndex = 0;
    RaceResultsGamepadNav.Reset();
    if (bRestoreCameraView && bHasSavedPreFinishCameraView)
    {
        Chase.View = SavedPreFinishCameraView;
        bHasSavedPreFinishCameraView = false;
    }
}

void ATourDriver::UpdateRaceFinishState(float Dt)
{
    if (bParticipantCar || bMenu || bStraight || Route.Length <= 0. || Dt <= 0.f) return;
    if (FinalLapBannerRemainingS > 0.0)
    {
        FinalLapBannerRemainingS = FMath::Max(0.0, FinalLapBannerRemainingS - double(Dt));
    }
    QualifyingPbBanner.Step(double(Dt));

    const bool bInteractiveFinish = ShouldRunInteractiveFinishSequence();
    if (!bInteractiveFinish && !FinishPresentation.IsActive()) return;

    const bool bSpectate = IsSpectatorSession();

    // Trigger FINAL LAP banner when entering the last lap (for LapGoal >= 2).
    if (FinishPresentation.Phase == TourRace::EFinishPresentationPhase::Racing
        && !bFinalLapTriggered && ActiveLapGoal >= 2)
    {
        int32 RefLaps = Lap.Count;
        if (bSpectate && !Standings.IsEmpty())
        {
            RefLaps = Standings[0].LapCount;
        }
        if (RefLaps == ActiveLapGoal - 1)
        {
            bFinalLapTriggered = true;
            FinalLapBannerRemainingS = TourRace::FinalLapBannerDurationS;
            UE_LOG(LogTemp, Display, TEXT("TOUR FINAL LAP triggered goal=%d mode=%s"),
                ActiveLapGoal, *TourMenu::RaceModeId(ActiveRaceMode));
        }
    }

    bool bLeaderFinished = false;
    bool bFocusedFinished = false;
    if (bSpectate)
    {
        for (const ATourDriver* Car : RaceCars)
        {
            if (IsValid(Car) && Car->HasCarFinishedRace())
            {
                bLeaderFinished = true;
                break;
            }
        }
        if (const ATourDriver* FocusCar = GetFocusedCar())
        {
            bFocusedFinished = FocusCar->HasCarFinishedRace();
        }
    }

    const bool bWasRacing = (FinishPresentation.Phase == TourRace::EFinishPresentationPhase::Racing);
    const bool bTriggerCrossing = bSpectate ? (bLeaderFinished && bFocusedFinished) : HasCarFinishedRace();

    if (bWasRacing && bTriggerCrossing)
    {
        if (SettingsMenu.bOpen) CloseSettings();
        if (PauseMenu.bOpen) ClosePauseMenu();
        SavedPreFinishCameraView = Chase.View;
        bHasSavedPreFinishCameraView = true;
    }

    TourRace::FFinishStepInput StepIn;
    StepIn.bSkipPressed = bPendingFinishSkip;
    bPendingFinishSkip = false;
    StepIn.bTriggerCrossing = bTriggerCrossing;
    StepIn.bSpectateMode = bSpectate;
    StepIn.bManualCooldownLap = !bSpectate && Settings.bManualCooldownLap;
    StepIn.bLeaderFinished = bLeaderFinished;
    StepIn.bFocusedCarFinished = bFocusedFinished;
    StepIn.CrossingRank = GetCarRank(bSpectate ? FocusCarIndex : 0);
    StepIn.CrossingRaceElapsedS = GetRaceElapsedSeconds();

    TourRace::StepFinishPresentation(FinishPresentation, double(Dt), StepIn);

    // Maintain backward-compatible mirrors for existing HUD/tests.
    CheckeredBannerElapsedS = FinishPresentation.TotalElapsedS;
    CheckeredBannerRank = FinishPresentation.CrossingRank;
    if (FinishPresentation.Phase == TourRace::EFinishPresentationPhase::Racing)
    {
        RaceFinishPhase = TourRace::ERaceFinishPhase::Racing;
    }
    else if (FinishPresentation.IsResultsOpen())
    {
        RaceFinishPhase = TourRace::ERaceFinishPhase::ResultsOverlay;
    }
    else
    {
        RaceFinishPhase = TourRace::ERaceFinishPhase::CheckeredBanner;
    }

    if (FinishPresentation.bTriggerCheckeredChime && DriveSound)
    {
        DriveSound->TriggerStartTone(TourSound::EStartToneKind::CheckeredFlag, 0, 0.90f);
    }

    const ATourDriver* FocusCar = GetFocusedCar();
    const int32 FocusIdx = bSpectate ? FocusCarIndex : 0;
    const double RawCrossTimeS = (FocusCar && FocusCar->HasCarFinishedRace())
        ? FocusCar->GetCarRawFinishTimeS()
        : GetRaceElapsedSeconds();
    const double CrossSpeedKph = FocusCar ? FocusCar->Speed : Speed;

    if (bWasRacing && FinishPresentation.IsActive())
    {
        EmitFinishReplayEvent(TourReplay::EFinishReplayEventKind::Crossing,
            FocusIdx, FinishPresentation.CrossingRank, RawCrossTimeS, CrossSpeedKph);
        UE_LOG(LogTemp, Display, TEXT("TOUR CHECKERED FLAG rank=P%d mode=%s manualCooldown=%d elapsed=%.3fs"),
            FinishPresentation.CrossingRank, *TourMenu::RaceModeId(ActiveRaceMode),
            FinishPresentation.bManualCooldownMode ? 1 : 0, GetRaceElapsedSeconds());
    }
    else if (FinishPresentation.bPhaseChangedThisStep)
    {
        EmitFinishReplayEvent(TourReplay::EFinishReplayEventKind::PhaseChanged,
            FocusIdx, FinishPresentation.CrossingRank, RawCrossTimeS, CrossSpeedKph);
    }

    if (FinishPresentation.bSkipTriggeredThisStep)
    {
        EmitFinishReplayEvent(
            FinishPresentation.bManualCooldownMode
                ? TourReplay::EFinishReplayEventKind::ManualCooldownTriggered
                : TourReplay::EFinishReplayEventKind::FastForwardSkipped,
            FocusIdx, FinishPresentation.CrossingRank, RawCrossTimeS, CrossSpeedKph);
    }

    if (FinishPresentation.bEnteredResultsReveal)
    {
        OpenRaceResultsOverlay();
        EmitFinishReplayEvent(TourReplay::EFinishReplayEventKind::ResultsOpened,
            FocusIdx, FinishPresentation.CrossingRank, RawCrossTimeS, CrossSpeedKph);
    }

    if (FinishPresentation.IsActive())
    {
        RecordFinishReplayPoseSample();
    }
}

void ATourDriver::OpenRaceResultsOverlay()
{
    const double TrackLengthM = Route.Length * 0.01;
    const double RaceElapsedS = GetRaceElapsedSeconds();
    TArray<TourRace::FCarFinishInput> Inputs;
    Inputs.Reserve(FMath::Max(1, RaceCars.Num()));

    auto AppendCar = [&](const ATourDriver* Car, int32 FallbackIndex)
    {
        if (!IsValid(Car)) return;
        TourRace::FCarFinishInput In;
        In.CarIndex = Car->DriverIdentity.CarIndex >= 0 ? Car->DriverIdentity.CarIndex : FallbackIndex;
        In.Identity = Car->DriverIdentity;
        In.VehicleId = Car->Vehicle().Model;
        In.CompletedLaps = Car->Lap.Count;
        In.TotalProgressM = double(Car->Lap.Count) * TrackLengthM + Car->Lap.Progress * 0.01;
        In.BestCleanLapS = Car->Lap.Best;
        In.TotalPenaltyS = Car->GetTotalPenaltySeconds();
        In.WarningCount = Car->GetPenaltyLedger().WarningCount;
        In.PenaltyCount = Car->GetPenaltyLedger().PenaltyCount;
        In.bFinished = Car->HasCarFinishedRace();
        In.RawFinishTimeS = Car->GetCarRawFinishTimeS();
        Inputs.Add(MoveTemp(In));
    };

    if (RaceCars.IsEmpty())
    {
        AppendCar(this, 0);
    }
    else
    {
        for (int32 I = 0; I < RaceCars.Num(); ++I)
            AppendCar(RaceCars[I].Get(), I);
    }

    FinalResults = TourRace::ComputeFinalResults(Inputs, ActiveLapGoal, TrackLengthM, RaceElapsedS);
    FinishPresentation.bResultsComputed = true;
    RaceFinishPhase = TourRace::ERaceFinishPhase::ResultsOverlay;
    RaceResultsFocusIndex = 0;
    RaceResultsGamepadNav.Reset();
    StopGamepadHaptics();
    // Live-Track Race Results (Option C): DO NOT call SetDrivePauseWorldState(true)!
    // The 3D world, cooldown cruise cars, crossing rivals, and smoothly ducked/filtered
    // engine ambience stay LIVE behind the translucent dark-glass Results overlay.
    SetMenuSlateNavigationSuppressed(true);
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        PC->bShowMouseCursor = true;
        PC->bEnableClickEvents = true;
        FocusGameViewportForMenu(PC, true);
    }
    if (!FinalResults.IsEmpty())
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR RACE RESULTS opened (live-track) cars=%d winner=%s total=%.3fs penalty=+%.1fs"),
            FinalResults.Num(), *FinalResults[0].Identity.DisplayName,
            FinalResults[0].AdjustedTotalTimeS, FinalResults[0].TotalPenaltyS);
    }
}

void ATourDriver::SetRaceResultsFocusIndex(int32 Index)
{
    RaceResultsFocusIndex = TourMenu::WrapIndex(Index, 2);
}

void ATourDriver::TriggerRaceResultsAction(TourRace::ERaceResultsAction Action)
{
    if (bParticipantCar) return;
    ResetFinishPresentationState(/*bRestoreCameraView=*/true);
    SetMenuSlateNavigationSuppressed(false);
    SetDrivePauseWorldState(false);

    if (Action == TourRace::ERaceResultsAction::ReturnToMenu)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR RACE RESULTS action=ReturnToMenu"));
        EnterMenu();
        return;
    }

    UE_LOG(LogTemp, Display, TEXT("TOUR RACE RESULTS action=RaceAgain"));
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
    {
        if (bAutoDrive)
        {
            PC->bShowMouseCursor = true;
            PC->bEnableClickEvents = true;
            PC->SetInputMode(FInputModeGameAndUI().SetLockMouseToViewportBehavior(EMouseLockMode::LockOnCapture)
                .SetHideCursorDuringCapture(true));
        }
        else
        {
            PC->bShowMouseCursor = false;
            PC->bEnableClickEvents = false;
            PC->SetInputMode(FInputModeGameOnly().SetConsumeCaptureMouseDown(false));
        }
        if (PC->PlayerCameraManager)
        {
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
        }
    }
    ReturnToGrid();
}

void ATourDriver::HandleRaceResultsInput(APlayerController* PC, float /*Dt*/)
{
    // Guard interaction until ResultsCardAlpha >= 0.65 so fast-forward skip never double-triggers buttons.
    if (!PC || !IsRaceResultsInteractive()) return;
    const auto Press = [PC](FKey Key) { return PC->WasInputKeyJustPressed(Key); };
    const TourMenu::FGamepadNavEdge PadNav = RaceResultsGamepadNav.Step(
        PC->GetInputAnalogKeyState(EKeys::Gamepad_LeftX),
        PC->GetInputAnalogKeyState(EKeys::Gamepad_LeftY),
        false, false, 0.f, false, false, 0.f);

    if (Press(EKeys::Left) || Press(EKeys::A) || Press(EKeys::Gamepad_DPad_Left) || PadNav.StickX < 0)
    {
        SetRaceResultsFocusIndex(RaceResultsFocusIndex - 1);
    }
    else if (Press(EKeys::Right) || Press(EKeys::D) || Press(EKeys::Tab) || Press(EKeys::Gamepad_DPad_Right) || PadNav.StickX > 0)
    {
        SetRaceResultsFocusIndex(RaceResultsFocusIndex + 1);
    }
    else if (Press(EKeys::Enter) || Press(EKeys::SpaceBar) || Press(EKeys::Gamepad_FaceButton_Bottom))
    {
        TriggerRaceResultsAction(RaceResultsFocusIndex == 0
            ? TourRace::ERaceResultsAction::RaceAgain
            : TourRace::ERaceResultsAction::ReturnToMenu);
    }
    else if (Press(EKeys::Escape) || Press(EKeys::Gamepad_FaceButton_Right))
    {
        TriggerRaceResultsAction(TourRace::ERaceResultsAction::ReturnToMenu);
    }
}

void ATourDriver::CheckMultiCarCompletion()
{
    if (bMultiCarFinished || !IsSpectatorSession() || AutoLapGoal <= 0 || RaceCars.Num() <= 1) return;
    bool bAllDone = true;
    bool bAnyFailed = false;
    for (ATourDriver* Car : RaceCars)
    {
        if (!IsValid(Car)) { bAnyFailed = true; continue; }
        if (Car->Lap.Count < AutoLapGoal) bAllDone = false;
        const bool bCarEdgeOk = !Car->bHasEdgeExcursionSample
            || TourDrive::FTrackLimits::PassesEdgeRelativeGate(Car->Lap.bValid, Car->MaxEdgeExcursionCm);
        if (!Car->Lap.bValid || Car->Collisions > 0 || Car->SevereCarCollisions > 0
            || Car->LostContactFrames > 0 || !bCarEdgeOk)
            bAnyFailed = true;
    }
    const bool bTimedOut = GetRaceElapsedSeconds() > 420. * AutoLapGoal;
    if (!bAllDone && !bAnyFailed && !bTimedOut) return;

    bMultiCarFinished = true;
    bool bOk = bAllDone && !bAnyFailed && !bTimedOut;
    uint64 DeterminismDigest = 14695981039346656037ULL;
    int32 TotalPasses = 0, TotalSbs2s = 0, TotalMistakes = 0, TotalCleanAirMistakes = 0;
    int32 TotalFiaViol = 0, TotalThermalSamples = 0;
    int32 TotalCornerPedal = 0, TotalCornerFullBrk = 0, TotalCornerTrailBrk = 0, TotalCornerCoast = 0, TotalCornerThr = 0;
    double TotalSbsSec = 0.0, WorstThermalMinScale = 1.0, MaxFlashAllC = 0.0;
    for (int32 I = 0; I < RaceCars.Num(); ++I)
    {
        const ATourDriver* Car = RaceCars[I].Get();
        if (!IsValid(Car)) continue;
        const auto& S = Car->RaceStats;
        const bool bCarControls = Car->PeakThrottle > .5f && Car->PeakBrake > .05f
            && Car->Leftmost < -.05f && Car->Rightmost > .05f;
        if (!bCarControls) bOk = false;
        const int32 CarRank = GetCarRank(I);
        TotalPasses += S.CompletedPasses;
        TotalSbsSec += S.SideBySideSeconds;
        TotalSbs2s += S.SustainedSbsBattles2s;
        TotalMistakes += S.PressureMistakesTriggered;
        TotalCleanAirMistakes += S.CleanAirMistakesTriggered;
        TotalFiaViol += S.FiaMovingUnderBrakingViolations;
        TotalThermalSamples += S.ThermalCouplingSamples;
        TotalCornerPedal += S.CornerPedalSamples;
        TotalCornerFullBrk += S.CornerFullBrakeSamples;
        TotalCornerTrailBrk += S.CornerTrailBrakeSamples;
        TotalCornerCoast += S.CornerCoastSamples;
        TotalCornerThr += S.CornerThrottleSamples;
        WorstThermalMinScale = FMath::Min(WorstThermalMinScale, S.MinThermalPaceScale);
        MaxFlashAllC = FMath::Max(MaxFlashAllC, FMath::Max(S.PeakFrontFlashC, S.PeakRearFlashC));

        DeterminismDigest = TourModeRaceDetail::Fnv1aMixInt64(DeterminismDigest, I);
        DeterminismDigest = TourModeRaceDetail::Fnv1aMixInt64(DeterminismDigest, CarRank);
        DeterminismDigest = TourModeRaceDetail::Fnv1aMixInt64(DeterminismDigest, Car->Lap.Count);
        DeterminismDigest = TourModeRaceDetail::Fnv1aMixInt64(DeterminismDigest, FMath::RoundToInt64(Car->Lap.Best * 1000.0));
        DeterminismDigest = TourModeRaceDetail::Fnv1aMixInt64(DeterminismDigest, FMath::RoundToInt64(Car->Lap.Last * 1000.0));
        DeterminismDigest = TourModeRaceDetail::Fnv1aMixInt64(DeterminismDigest, S.CompletedPasses);
        DeterminismDigest = TourModeRaceDetail::Fnv1aMixInt64(DeterminismDigest, S.PressureMistakesTriggered);
        for (int32 M = 0; M < TourAI::ManeuverTypeCount; ++M)
            DeterminismDigest = TourModeRaceDetail::Fnv1aMixInt64(DeterminismDigest, S.ManeuverActivations[M]);

        UE_LOG(LogTemp, Display,
            TEXT("TOUR MULTI AI CAR[%d] rank=%d driver=%s personality=%s laps=%d last=%.3fs best=%.3fs maxKph=%.1f maxErr=%.2fm contactLoss=%d walls=%d carContacts=%d severe=%d trailFrac=%.3f trailShare=%.3f steerRms=%.3f abbeyBrk=%.1fm brookBrk=%.1fm brookMin=%.1f stoweBrk=%.1fm stoweMin=%.1f stoweExit=%.1f rcActive=%d sideBySide=%d overtake=%d defend=%d offComp=%d maxRcOff=%.2fm edgeExc=%+.3fm asphaltExc=%+.3fm"),
            I, CarRank, *Car->DriverIdentity.DisplayName, TourDrive::PersonalityName(Car->DriverIdentity.Personality),
            Car->Lap.Count, Car->Lap.Last, Car->Lap.Best, Car->PeakSpeed, Car->MaxDeviation * .01,
            Car->LostContactFrames, Car->Collisions, Car->CarContacts, Car->SevereCarCollisions,
            S.TrailBrakeFraction(), S.MeanTrailBrakeShare(), S.SteerRateRms(),
            S.AbbeyBrakeStartM, S.BrooklandsBrakeStartM, S.BrooklandsMinKph < 900. ? S.BrooklandsMinKph : 0.,
            S.StoweBrakeStartM, S.StoweMinKph < 900. ? S.StoweMinKph : 0., S.StoweExitKph,
            S.RacecraftActiveSamples, S.SideBySideSamples, S.OvertakeSamples, S.DefendSamples,
            S.OffLineCompSamples, S.MaxRacecraftOffsetAbsM,
            (Car->bHasEdgeExcursionSample ? Car->MaxEdgeExcursionCm : 0.) * .01,
            (Car->bHasEdgeExcursionSample ? Car->MaxAsphaltExcursionCm : 0.) * .01);
        UE_LOG(LogTemp, Display,
            TEXT("TOUR MULTI AI3 CAR[%d] arch=%s vu=%.2f passes=%d sbsSec=%.2f sbs2s=%d defMax=%.2fm defThr=%d def125=%d fiaViol=%d fiaBlk=(mub:%d,2m:%d,dive:%d,3w:%d) O=(%d,%d,%d,%d,%d,%d) D=(%d,%d,%d,%d) dirtyEsc=%d mistakes=%d cleanAirMistakes=%d peakP=%.2f flashF=%.1f flashR=%.1f treadF=%.1f treadR=%.1f thermMin=%.4f thermSamp=%d"),
            I, TourAI::FDriverDNA::ArchetypeName(Car->DriverIdentity.Archetype), Car->DriverIdentity.DriverDNA.LineStyleVU,
            S.CompletedPasses, S.SideBySideSeconds, S.SustainedSbsBattles2s,
            S.MaxDefendShiftM, S.ThreatenedDefenseSamples,
            S.DefendShiftOver125Samples, S.FiaMovingUnderBrakingViolations,
            S.FiaMoveUnderBrakeBlocks, S.FiaSecondMoveBlocks, S.FiaDiveBombBlocks, S.Fia3WideLifts,
            S.ManeuverActivationCount(TourAI::EManeuverType::SlipstreamLatePullInside),
            S.ManeuverActivationCount(TourAI::EManeuverType::InsideLateBrakeDive),
            S.ManeuverActivationCount(TourAI::EManeuverType::OutsideSweepMomentum),
            S.ManeuverActivationCount(TourAI::EManeuverType::OverUnderCutback),
            S.ManeuverActivationCount(TourAI::EManeuverType::DummyFeint),
            S.ManeuverActivationCount(TourAI::EManeuverType::SustainedSideBySide),
            S.ManeuverActivationCount(TourAI::EManeuverType::ProactiveOneMoveInside),
            S.ManeuverActivationCount(TourAI::EManeuverType::MidTrackSqueeze),
            S.ManeuverActivationCount(TourAI::EManeuverType::ExitProtectionDefense),
            S.ManeuverActivationCount(TourAI::EManeuverType::MultiCarMirrorManagement),
            S.ManeuverActivationCount(TourAI::EManeuverType::DirtyAirEscape),
            S.PressureMistakesTriggered, S.CleanAirMistakesTriggered, S.PeakPressureLevel,
            S.PeakFrontFlashC, S.PeakRearFlashC, S.PeakFrontTreadC, S.PeakRearTreadC,
            S.MinThermalPaceScale, S.ThermalCouplingSamples);
    }
    UE_LOG(LogTemp, Display,
        TEXT("TOUR MULTI AI3 SUMMARY cars=%d passes=%d sbsSec=%.2f sbs2s=%d medLatDiv=%.2fm singleFile=%.3f lineSpreadMax=%.2fm lineSpreadMed=%.2fm mistakes=%d cleanAirMistakes=%d fiaViol=%d maxFlashC=%.1f thermMin=%.4f thermSamp=%d aiTickAvgMs=%.4f digest=0x%016llx"),
        RaceCars.Num(), TotalPasses, TotalSbsSec, TotalSbs2s,
        RaceStats.MedianPackLatDivergenceM(), RaceStats.SingleFileOccupancyFrac(),
        RaceStats.LineFamilyCornerSpreadMaxM, RaceStats.LineFamilyCornerSpreadMedianM,
        TotalMistakes, TotalCleanAirMistakes, TotalFiaViol,
        MaxFlashAllC, WorstThermalMinScale, TotalThermalSamples,
        RaceStats.MeanAiTickMs(), DeterminismDigest);
    const int32 WinnerCarIdx = !Standings.IsEmpty() ? Standings[0].CarIndex : 0;
    double SlowestCornerMinKph = 0.0, LeaderCornerMinKph = 0.0, MinVRatio = 0.0;
    RaceStats.ComputePackCornerMinSpeedStats(WinnerCarIdx, SlowestCornerMinKph, LeaderCornerMinKph, MinVRatio);
    UE_LOG(LogTemp, Display,
        TEXT("TOUR MULTI AI4 PACK t40True=%.3fs t40Hud=%.3fs l1Gap=%.3fs l2Gap=%.3fs minVRatio=%.3f slowestMinKph=%.1f p1MinKph=%.1f hudErrMax=%.4fs hudErrSamp=%d passes=%d"),
        RaceStats.T40TrueGapS, RaceStats.T40HudGapS,
        RaceStats.EndLap1GapS, RaceStats.EndLap2GapS,
        MinVRatio, SlowestCornerMinKph, LeaderCornerMinKph,
        RaceStats.HudVsTrueGapMaxErrS, RaceStats.HudVsTrueGapSamples, TotalPasses);
    const double CornerDen = double(FMath::Max(1, TotalCornerPedal));
    UE_LOG(LogTemp, Display,
        TEXT("TOUR MULTI AI4 PEDAL cornerSamples=%d fullBrkPct=%.1f trailBrkPct=%.1f coastPct=%.1f thrPct=%.1f"),
        TotalCornerPedal,
        100.0 * double(TotalCornerFullBrk) / CornerDen,
        100.0 * double(TotalCornerTrailBrk) / CornerDen,
        100.0 * double(TotalCornerCoast) / CornerDen,
        100.0 * double(TotalCornerThr) / CornerDen);
    // Item 300 observational Frenet lattice & approach lateral offset distribution summary.
    {
        int32 LatTot = 0, LatCloseTot = 0, AppTot = 0;
        int32 AppAct080 = 0, AppAct180 = 0, AppAct280 = 0, AppCmd180 = 0, AppCmd280 = 0;
        double AppActSum = 0.0, AppActMax = 0.0, AppCmdMax = 0.0;
        TStaticArray<int32, TourAI::MaxLatticeCandidates> WSum, CWSum, CVSum;
        for (int32 C = 0; C < TourAI::MaxLatticeCandidates; ++C) { WSum[C] = 0; CWSum[C] = 0; CVSum[C] = 0; }
        for (int32 I = 0; I < RaceCars.Num(); ++I)
        {
            const ATourDriver* Car = RaceCars[I].Get();
            if (!IsValid(Car)) continue;
            const auto& S = Car->RaceStats;
            LatTot += S.LatticePostLaunchSamples;
            LatCloseTot += S.LatticeCloseSamples;
            AppTot += S.CloseApproachSamples;
            AppAct080 += S.CloseApproachActOff080Samples;
            AppAct180 += S.CloseApproachActOff180Samples;
            AppAct280 += S.CloseApproachActOff280Samples;
            AppCmd180 += S.CloseApproachCmdOff180Samples;
            AppCmd280 += S.CloseApproachCmdOff280Samples;
            AppActSum += S.CloseApproachActOffSumM;
            AppActMax = FMath::Max(AppActMax, S.CloseApproachActOffMaxM);
            AppCmdMax = FMath::Max(AppCmdMax, S.CloseApproachCmdOffMaxM);
            for (int32 C = 0; C < TourAI::MaxLatticeCandidates; ++C)
            {
                WSum[C] += S.LatticeWinSamples[C];
                CWSum[C] += S.LatticeCloseWinSamples[C];
                CVSum[C] += S.LatticeCloseValidSamples[C];
            }
        }
        const double DenAll = double(FMath::Max(1, LatTot));
        const double DenClose = double(FMath::Max(1, LatCloseTot));
        const double DenApp = double(FMath::Max(1, AppTot));
        UE_LOG(LogTemp, Display,
            TEXT("TOUR MULTI AI4 LATTICE all=%d winPct=(C0:%.1f,C1:%.1f,C2:%.1f,C3:%.1f,C4:%.1f,C5:%.1f,C6:%.1f,C7:%.1f,C8:%.1f) close=%d closeWinPct=(C0:%.1f,C1:%.1f,C2:%.1f,C3:%.1f,C4:%.1f,C5:%.1f,C6:%.1f,C7:%.1f,C8:%.1f) closeValidPct=(C1:%.1f,C2:%.1f,C5:%.1f,C6:%.1f,C7:%.1f)"),
            LatTot,
            100.0 * WSum[0] / DenAll, 100.0 * WSum[1] / DenAll, 100.0 * WSum[2] / DenAll,
            100.0 * WSum[3] / DenAll, 100.0 * WSum[4] / DenAll, 100.0 * WSum[5] / DenAll,
            100.0 * WSum[6] / DenAll, 100.0 * WSum[7] / DenAll, 100.0 * WSum[8] / DenAll,
            LatCloseTot,
            100.0 * CWSum[0] / DenClose, 100.0 * CWSum[1] / DenClose, 100.0 * CWSum[2] / DenClose,
            100.0 * CWSum[3] / DenClose, 100.0 * CWSum[4] / DenClose, 100.0 * CWSum[5] / DenClose,
            100.0 * CWSum[6] / DenClose, 100.0 * CWSum[7] / DenClose, 100.0 * CWSum[8] / DenClose,
            100.0 * CVSum[1] / DenClose, 100.0 * CVSum[2] / DenClose, 100.0 * CVSum[5] / DenClose,
            100.0 * CVSum[6] / DenClose, 100.0 * CVSum[7] / DenClose);
        UE_LOG(LogTemp, Display,
            TEXT("TOUR MULTI AI4 APPROACH samples=%d actOff>=0.8m=%.1f%% actOff>=1.8m=%.1f%% actOff>=2.8m=%.1f%% actMean=%.2fm actMax=%.2fm cmdOff>=1.8m=%.1f%% cmdOff>=2.8m=%.1f%% cmdMax=%.2fm"),
            AppTot,
            100.0 * AppAct080 / DenApp, 100.0 * AppAct180 / DenApp, 100.0 * AppAct280 / DenApp,
            AppActSum / DenApp, AppActMax,
            100.0 * AppCmd180 / DenApp, 100.0 * AppCmd280 / DenApp, AppCmdMax);
    }
    UE_LOG(LogTemp, Display, TEXT("TOUR MULTI AI %s cars=%d goalLaps=%d time=%.3f s"),
        bOk ? TEXT("PASS") : TEXT("FAIL"), RaceCars.Num(), AutoLapGoal, GetRaceElapsedSeconds());
    FPlatformMisc::RequestExitWithStatus(false, bOk ? 0 : 1);
}

void ATourDriver::TickParticipantCar(float Dt)
{
    if (!Body || Dt <= 0.f || !Racer) return;
    Time += Dt;
    const FTransform T = GetActorTransform();
    const FVector Position = T.GetLocation(), Forward = GetActorForwardVector();
    const FVector Velocity = Chassis->GetPhysicsLinearVelocity() * .01;
    const TourDrive::FProjection Road = Route.Project3D(Position, LastRoadEdge);
    LastRoadEdge = Road.Edge;
    bWrongWay = (FVector2D(Velocity) | Road.Tangent) < -3.;
    Speed = Velocity.Size2D() * 3.6;
    const auto& CarSpec = Vehicle();
    const double MaxLockDeg = CarSpec.SteerMaxLockDeg;
    const double PeakAlphaDeg = FMath::RadiansToDegrees(TireState.Params.PeakSlipAngle);
    const double EstMaxLatMps2 = CarSpec.EstMaxLatG * 9.81;
    const float Limit = (bUltra && !bPhysicsCompat)
        ? float(TourSteering::PhysicalSteerLimitDeg(Velocity.Size2D(),
            bGT3 ? TireState.Profile.WheelbaseM : 3.0, MaxLockDeg, PeakAlphaDeg, EstMaxLatMps2))
        : FMath::Clamp(33.0 / (1.f + .00053f * Speed * Speed), bUltra ? .35 : 3., 33.0);

    const TourStart::FTourStartSequenceState& StartState = GetStartSequence();
    double PlayerGapAheadM = 0.0;
    if (ActiveGridSlot.ReleaseDelayS > 0.0 && SessionOwner && Route.Length > 100.0)
    {
        const double TrackLenM = Route.Length * 0.01;
        const double PlayerTotalM = double(SessionOwner->Lap.Count) * TrackLenM + SessionOwner->Lap.Progress * 0.01;
        const double MyTotalM = double(Lap.Count) * TrackLenM + Lap.Progress * 0.01;
        PlayerGapAheadM = FMath::Max(0.0, PlayerTotalM - MyTotalM);
    }
    const bool bStartHold = TourRace::IsCarStaggeredLaunchHoldActive(
        StartState.IsHoldActive(),
        StartState.bEnabled,
        StartState.RaceElapsedS,
        ActiveGridSlot.ReleaseDelayS,
        PlayerGapAheadM,
        true,
        true,
        Racer->Difficulty,
        DriverIdentity.CarIndex,
        DriverIdentity.DriverDNA);
    const auto& Layout = Body->Layout();
    float Input = 0.f, Pedal = 0.f, Brake = 0.f;
    int32 AiRecoveryShift = 0;
    TourAI::FAIRecoveryOutput AiRecOut;
    const bool bShiftActive = bGT3 && (TireState.ShiftBlipTimer > 0. || TireState.ShiftEngageTimer > 0.);
    if (bStartHold)
    {
        const TourStart::ETourStartPhase RevPhase = StartState.IsHoldActive()
            ? StartState.Phase : TourStart::ETourStartPhase::AllRedHold;
        Input = 0.f;
        Brake = 0.f;
        Pedal = TourDrive::ComputeGridLaunchRevPedal(
            RevPhase, StartState.ElapsedS, StartState.LitRedLights,
            DriverIdentity.CarIndex, DriverIdentity.Personality);
        TargetSpeed = 0.;
        AiRecoveryState.Reset();
    }
    else
    {
        if (bUltra && !bGT3)
        {
            Racer->Car.AvailableDCWatts = Battery.AvailableW(Dt);
            Racer->SetPowerBudget(Battery.AvailableW(1.0));
        }
        double CarGravelFrac = 0.;
        if (ContactSim)
        {
            for (int32 I = 0; I < 4; ++I)
                CarGravelFrac = FMath::Max(CarGravelFrac, ContactSim->PatchInfo[I].GravelFraction);
        }
        AiRecOut = StepAiTrackRecovery(Dt, Position, Forward, Velocity, Road, CarGravelFrac);
        if (AiRecOut.bRequestSafeTeleport)
        {
            PrecomputedAiDrive.bValid = false;
            RecoverAiCarToTrack();
            return;
        }
        if (PrecomputedAiDrive.bValid
            && PrecomputedAiDrive.FrameCounter == GFrameCounter
            && PrecomputedAiDrive.Dt == Dt
            && PrecomputedAiDrive.RoadEdge == Road.Edge
            && PrecomputedAiDrive.Limit == Limit
            && PrecomputedAiDrive.bShiftActive == bShiftActive)
        {
            Input = PrecomputedAiDrive.Input;
            Pedal = PrecomputedAiDrive.Pedal;
            Brake = PrecomputedAiDrive.Brake;
            TargetSpeed = PrecomputedAiDrive.TargetSpeed;
            PrecomputedAiDrive.bValid = false;
        }
        else
        {
            PrecomputedAiDrive.bValid = false;
            Racer->SetSurfaceFeedback(CarGravelFrac, Powertrain.MaxTireDebris);
            Racer->SetPhysics16Context(BuildCurrentPhysics16Context());
            Racer->Drive(Dt, Road.Edge, FVector2D(Position), FVector2D(Forward), FVector2D(Velocity),
                Chassis->GetPhysicsAngularVelocityInRadians().Z, PreviousSlip, Layout.Rear, Layout.Base(),
                Limit, Input, Pedal, Brake, TargetSpeed, bShiftActive, Position.Z);
        }
        if (AiRecOut.bOverrideControls)
        {
            Input = AiRecOut.SteerNorm;
            Pedal = AiRecOut.Throttle;
            Brake = AiRecOut.Brake;
            AiRecoveryShift = AiRecOut.ShiftRequest;
            TargetSpeed = AiRecOut.RejoinSpeedCapMps * 3.6;
        }
        // AI 4.3 Wave 2 (P1-04): Unified SharedHighBrakePlan-grounded post-finish CooldownCruise
        // (shared identically with Spectate Car 0 & Player auto-cruise; 0.55f emergency T1 brake cap!).
        // Strictly gated on interactive finish sessions so headless CI / -TourAILaps racing AI remains untouched.
        if (bCarFinishedRace && SessionOwner && (SessionOwner->ShouldRunInteractiveFinishSequence() || SessionOwner->IsFinishSequenceActive()))
        {
            PostFinishElapsedS += double(Dt);
            if (PostFinishElapsedS >= TourRace::FinishConstants::AiPostFinishDelayS)
            {
                const float CooldownBlend = float(FMath::SmoothStep(
                    TourRace::FinishConstants::AiPostFinishDelayS,
                    TourRace::FinishConstants::AiPostFinishDelayS + 1.0,
                    PostFinishElapsedS));
                TStaticArray<TourAI::FCarKinematicInput, 16> NearbyKin;
                int32 NumNearby = 0;
                for (int32 J = 0; J < SessionOwner->CarTrackStates.Num() && NumNearby < 16; ++J)
                {
                    const auto& Other = SessionOwner->CarTrackStates[J];
                    TourAI::FCarKinematicInput& K = NearbyKin[NumNearby++];
                    K.CarIndex = Other.CarIndex;
                    K.StationM = Other.StationM;
                    K.LateralM = Other.LateralM;
                    K.SpeedMps = Other.SpeedMps;
                    K.HalfWidthM = Other.HalfWidthM;
                    K.HalfLengthM = Other.HalfLengthM;
                    K.FrontOverhangM = Other.FrontOverhangM;
                    K.RearOverhangM = Other.RearOverhangM;
                }
                TourAI::FCooldownCruiseInput CoolIn;
                CoolIn.Route = &Route;
                CoolIn.SharedPlan = SessionOwner->SharedHighBrakePlan.IsValid()
                    ? &SessionOwner->SharedHighBrakePlan
                    : (Racer->SharedPlan.IsValid() ? &Racer->SharedPlan : nullptr);
                CoolIn.RoadAlongCm = Road.Along;
                CoolIn.RoadEdge = Road.Edge;
                CoolIn.TrackHalfWidthM = Route.HalfWidthAtEdge(Road.Edge) * 0.01;
                CoolIn.CarHalfWidthM = Racer->Car.HalfWidth;
                CoolIn.EgoStationM = Road.Along * 0.01;
                CoolIn.EgoLateralM = FVector2D::CrossProduct(Road.Tangent, FVector2D(Position) - Road.Point) * 0.01;
                CoolIn.SpeedMps = Velocity.Size2D();
                CoolIn.MaxCruiseSpeedKph = TourRace::FinishConstants::CooldownMaxSpeedKph;
                CoolIn.EffectiveBrakeDecelMps2 = Racer->BuildCapabilityView(FMath::Max(15.0, Velocity.Size2D())).EffectiveBrakeDecelMps2;
                CoolIn.NearbyCars = NumNearby > 1 ? NearbyKin.GetData() : nullptr;
                CoolIn.NumNearbyCars = NumNearby;
                CoolIn.EgoCarIndex = DriverIdentity.CarIndex;

                const TourAI::FCooldownCruiseOutput CoolOut =
                    TourAI::FTourAILongitudinalArbitrator::EvaluateCooldownCruise(CoolIn);
                Pedal = FMath::Lerp(Pedal, CoolOut.Throttle, CooldownBlend);
                Brake = FMath::Lerp(Brake, CoolOut.Brake, CooldownBlend);
                if (CoolOut.bEmergencyCornerBraking)
                {
                    Brake = FMath::Max(Brake, CoolOut.Brake);
                    Pedal = 0.f;
                }
                TargetSpeed = FMath::Lerp(TargetSpeed, CoolOut.TargetSpeedKph, double(CooldownBlend));
            }
        }
        PeakThrottle = FMath::Max(PeakThrottle, Pedal);
        PeakBrake = FMath::Max(PeakBrake, Brake);
        PeakSpeed = FMath::Max(PeakSpeed, Speed);
        MaxDeviation = FMath::Max(MaxDeviation, Road.Distance);
        const double HalfWCm = Route.HalfWidthAtEdge(Road.Edge);
        const double OuterTireSpanCm = Layout.HalfTrack + TourDrive::FTrackLimits::TireTreadHalfCm;
        const double SignedAcrossCm = FVector2D::CrossProduct(Road.Tangent, FVector2D(Position) - Road.Point);
        const double KerbWidthCm = Route.Survey.IsValid() ? Route.Survey->KerbStyle.WidthCm : TourDrive::FTrackLimits::KerbWidthCm;
        const double KerbProbeCm = SignedAcrossCm >= 0. ? (HalfWCm + 0.5 * KerbWidthCm) : -(HalfWCm + 0.5 * KerbWidthCm);
        const double ActiveKerbCm = (Route.KerbAt(Road.Along, KerbProbeCm, HalfWCm) > .05) ? KerbWidthCm : 0.;
        const double LegalEdgeExcCm = TourDrive::FTrackLimits::ComputeEdgeExcursionCm(
            Road.Distance, HalfWCm, OuterTireSpanCm, ActiveKerbCm);
        const double AsphaltEdgeExcCm = TourDrive::FTrackLimits::ComputeEdgeExcursionCm(
            Road.Distance, HalfWCm, OuterTireSpanCm, 0.);
        MaxEdgeExcursionCm = bHasEdgeExcursionSample ? FMath::Max(MaxEdgeExcursionCm, LegalEdgeExcCm) : LegalEdgeExcCm;
        MaxAsphaltExcursionCm = bHasEdgeExcursionSample ? FMath::Max(MaxAsphaltExcursionCm, AsphaltEdgeExcCm) : AsphaltEdgeExcCm;
        bHasEdgeExcursionSample = true;
    }

    // Single-stage steering bandwidth is owned by FRacingDriver (eliminates 7 Hz double lag).
    Steer = Input * Limit;
    ThrottleInput = Pedal;
    BrakeInput = Brake;
    SteeringInput = FMath::Clamp(Steer / Limit, -1.f, 1.f);
    bRunning = !bStartHold && (bRunning || Pedal > .05f || Speed > 1.);
    const TourDrive::FTrackLimitsSample LimitsSample = UpdateCarTrackLimitsDetailed(Dt, Position, Forward, Road.Edge, bRunning && !bStartHold);
    const int32 PreviousCount = Lap.Count;
    TickCarStewardAndLap(Dt, Position, Velocity, Road, LimitsSample, bRunning && !bStartHold);
    if (!bStartHold)
    {
        Leftmost = FMath::Min(Leftmost, SteeringInput);
        Rightmost = FMath::Max(Rightmost, SteeringInput);
        if (Lap.Count != PreviousCount || Lap.Progress >= LastProgress + 200. || ((FVector2D(Velocity) | Road.Tangent) > 2.5))
        {
            if (Lap.Count != PreviousCount || Lap.Progress >= LastProgress + 200.)
                LastProgress = Lap.Progress;
            StalledSeconds = 0.;
        }
        else StalledSeconds += Dt;
        const bool bNeedsAiRecovery = AiRecOut.bRecovering
            || (IsRaceCountingMode() ? (Road.Distance > 1500.0) : !Lap.bValid)
            || Position.Z < Route.FallOutFloorZCm() || StalledSeconds > 5.;
        if (bNeedsAiRecovery)
        {
            if (!bRecovering)
            {
                UE_LOG(LogTemp, Warning, TEXT("TOUR AI[%s] recovery phase=%d station=%.1f m error=%.2f m stalled=%.2f s"),
                    *DriverIdentity.ShortCode, int32(AiRecOut.Phase), Road.Along * .01, Road.Distance * .01, StalledSeconds);
                Instruments.ResetHudVisualHistory();
            }
            bRecovering = true;
            if (!IsRaceCountingMode()) Lap.bValid = false;
        }
        else bRecovering = false;
    }
    else
    {
        StalledSeconds = 0.;
        bRecovering = false;
    }

    int32 Contacts = 0;
    double MaxSlip = 0.;
    double Kerb = 0.;
    TourSound::FFrame Sound;
    Body->SetBrakeIntensity(BrakeInput);
    TourUltra::FContact Patches[4];
    double BeyondEdge[4] = {}, WheelKerb[4] = {};
    const double BodyKg = bUltra ? TireState.Profile.MassKg : TourModeInternal::LegacyCarMassKg;
    // Wave 2B: Pass read-only 2048x64 FTourWetnessSnapshot into Chaos FControls (zero binary bWetMode override).
    const TSharedPtr<const TourWetness::FTourWetnessSnapshot> PartWetSnap =
        IsValid(Circuit) ? Circuit->GetWetnessSnapshot() : nullptr;
    const bool bPartWetSnapActive = PartWetSnap.IsValid() && PartWetSnap->IsWetActive();
    const bool bPartLegacyWetFallback = !bPartWetSnapActive && TireState.bBrakePackage && TireState.BrakeControllerConfig.bWetMode;
    const float Wetness = bPartLegacyWetFallback ? 1.f : 0.f;
    const bool bInMultiCarRace = (SessionOwner && SessionOwner->GetRaceCarCount() > 1) || RaceCars.Num() > 1;
    const double ActiveDraft = (!bStartHold && Racer && bInMultiCarRace) ? Racer->GetActiveAeroDraft() : 0.;
    TireState.AeroDraft = ActiveDraft;
    const double LatAccelMps2Pre = Chassis->GetPhysicsAngularVelocityInRadians().Z * Velocity.Size2D();
    const int32 AdvisoryShift = (!bStartHold && !AiRecOut.bOverrideControls && bGT3 && Racer)
        ? Racer->ComputeAdvisoryShift(Road.Edge, Velocity.Size2D(), Brake, LatAccelMps2Pre,
            TireState.Gear, TireState.Profile.WheelRadiusM, TireState.Profile.FinalDrive,
            TireState.Profile.GearRatios, 6, TireState.Profile.RedlineRpm, bShiftActive)
        : 0;
    TireState.DamageState.SetMode(static_cast<TourDamage::EDamageMode>(Settings.DamageMode));
    const TourTrackRegistry::FTourTrackDescriptor& PartTrackDesc = IsValid(Circuit)
        ? Circuit->GetDescriptor()
        : TourTrackRegistry::ById(ActiveTrackId());
    FVector PartWindWorldMps = FVector::ZeroVector;
    double PartWeatherAmbientC = TourPhysics::FTrackEnvironment::UnsetTempSentinelC;
    bool bHasPartWeatherAmbient = false;
    if (const UWorld* WxWorld = GetWorld())
    {
        if (const UTourWeatherSubsystem* WxSub = WxWorld->GetSubsystem<UTourWeatherSubsystem>())
        {
            const TourWeather::FTourWeatherVisualState& WxVis = WxSub->GetVisualState();
            PartWindWorldMps = FVector(double(WxVis.WindVelocityMps.X), double(WxVis.WindVelocityMps.Y), 0.0);
            PartWeatherAmbientC = double(WxVis.AmbientTempC);
            bHasPartWeatherAmbient = true;
        }
    }
    // Post-2.1 Parity Bugfix: share identical ResolveTrackEnvironment SSOT across Car 0 and AI Cars 1..11.
    const TourPhysics::FTrackEnvironment PartTrackEnv = TourAero::ResolveTrackEnvironment(
        PartTrackDesc.AltitudeM, PartWeatherAmbientC, bHasPartWeatherAmbient, bGT3);
    const double PartAirDensityKgM3 = PartTrackEnv.AirDensityKgM3;
    if (bGT3)
    {
        TireState.AeroAirDensityKgM3 = PartAirDensityKgM3;
        TireState.AeroWindWorldMps = PartWindWorldMps;
        TireState.TrackAmbientTempC = PartTrackEnv.AmbientTempC;
    }

    TourContact::FControls ParticipantControls{Pedal, Brake, Steer, GripScale, Wetness, AiRecoveryShift};
    ParticipantControls.WetnessSnapshot = bPartWetSnapActive ? PartWetSnap : nullptr;
    ParticipantControls.bLegacyWetnessOverride = bPartLegacyWetFallback;
    ParticipantControls.AeroAirDensityKgM3 = PartAirDensityKgM3;
    ParticipantControls.AeroWindWorldMps = bGT3 ? PartWindWorldMps : FVector::ZeroVector;
    if (bGT3)
    {
        ParticipantControls.AmbientTempC = PartTrackEnv.AmbientTempC;
    }
    auto ApplyAI2Controls = [](auto& Controls, double Draft, int32 AdvShift, bool bHold)
    {
        if constexpr (requires { Controls.AeroDraft; })
            Controls.AeroDraft = FMath::Clamp(Draft, 0., 1.);
        if constexpr (requires { Controls.AdvisoryShiftRequest; })
            Controls.AdvisoryShiftRequest = AdvShift;
        if constexpr (requires { Controls.bStartHold; })
            Controls.bStartHold = bHold;
    };
    ApplyAI2Controls(ParticipantControls, ActiveDraft, AdvisoryShift, bStartHold);
    const bool Scheduled = ContactSim && ContactSim->Begin(true, Road.Edge, ParticipantControls);
    if (Scheduled)
    {
        Contacts = ContactSim->Contacts;
        MaxSlip = ContactSim->Slip;
        Kerb = ContactSim->Kerb;
        for (int32 I = 0; I < 4; ++I)
        {
            Patches[I] = ContactSim->Patches[I];
            BeyondEdge[I] = ContactSim->Beyond[I];
            WheelKerb[I] = ContactSim->Amount[I];
        }
        if (ContactSim->SubstepsLast > 0) SolverSubsteps = ContactSim->SubstepsLast;
    }
    LastKerb = Kerb;
    const ATourDriver* FocusCar = SessionOwner ? SessionOwner->GetFocusedCar() : this;
    const bool bIsFocusedCar = (FocusCar == this);
    // Item 295 (T1.7): Skip HUD-only instrument smoothing for unfocused AI cars and skip
    // per-wheel audio telemetry for distant unfocused AI cars beyond rival spatial range (205 m + margin).
    // Zero impact on physics, AI racecraft, FIA track limits, or focused/audible rival fidelity.
    constexpr double RivalAudioCullDistSqCm = 22500.0 * 22500.0;
    const bool bNeedSoundFrame = bIsFocusedCar || !IsValid(FocusCar)
        || (FVector::DistSquared(Position, FocusCar->GetActorLocation()) <= RivalAudioCullDistSqCm);

    if (bIsFocusedCar)
    {
        for (int32 I = 0; I < 4; ++I)
        {
            const auto& Patch = Patches[I];
            const double Static = BodyKg * 9.81 * (I < 2 ? Layout.Rear : Layout.Front) / (2. * Layout.Base());
            const auto& Tire = Powertrain.Wheel[I];
            const FVector2D Force(Tire.LongitudinalN(), Tire.LateralN);
            Sound.Road.AddWheel(Patch.LoadN / Static, Patch.SlipAngleRad, Brake,
                BeyondEdge[I], WheelKerb[I], bUltra ? FMath::Abs(Powertrain.Wheel[I].SlipRatio) : -1.);
            Instruments.Tires[I].Update(Dt, Patch.LoadN / Static, Force.Size() / FMath::Max(1., Tire.GripN), Patch.SlipAngleRad);
        }
        UpdateCarInstruments(Dt, Forward, Velocity, BodyKg, Pedal, false);
        Instruments.UpdateSplit(Lap, Route.Length);
        BuildCarSoundFrame(Sound);
        LastSoundFrame = Sound;
    }
    else
    {
        // HUD 2.3A: Track lightweight zero-alloc sector splits for ALL unfocused participant cars
        // (including distant cars beyond rival audio range) so RaceAwarenessTracker.SessionBestSectorS
        // reflects true multi-car session bests and Spectate focus switches retain accurate sector history.
        Instruments.UpdateSplit(Lap, Route.Length, /*bLightweightSectorOnly=*/true);

        if (bNeedSoundFrame)
        {
            // Keep Gear/Rpm lightweight-synced for audible rival engine synthesis without HUD smoothing overhead.
            if (bGT3)
            {
                Instruments.Gear = Powertrain.Gear;
                Instruments.Rpm = Powertrain.EngineRpm > 0. ? Powertrain.EngineRpm : Powertrain.Rpm[0];
            }
            else if (IsStartHoldActive() && Powertrain.EngineRpm > 0.)
            {
                Instruments.Gear = 1;
                Instruments.Rpm = Powertrain.EngineRpm;
            }
            else
            {
                Instruments.UpdateGear(Velocity.Dot(Forward) * 3.6, Pedal);
            }
            for (int32 I = 0; I < 4; ++I)
            {
                const auto& Patch = Patches[I];
                const double Static = BodyKg * 9.81 * (I < 2 ? Layout.Rear : Layout.Front) / (2. * Layout.Base());
                Sound.Road.AddWheel(Patch.LoadN / Static, Patch.SlipAngleRad, Brake,
                    BeyondEdge[I], WheelKerb[I], bUltra ? FMath::Abs(Powertrain.Wheel[I].SlipRatio) : -1.);
            }
            BuildCarSoundFrame(Sound);
            LastSoundFrame = Sound;
        }
    }

    if (Body && bGT3)
    {
        TourExhaustBackfire::FTourExhaustBackfireTelemetry BackfireTel;
        BackfireTel.Rpm = float(Powertrain.EngineRpm > 0. ? Powertrain.EngineRpm : Powertrain.Rpm[0]);
        BackfireTel.RedlineRpm = float(Instruments.DisplayRedline > 0. ? Instruments.DisplayRedline : CarSpec.RedlineRpm);
        BackfireTel.Throttle = ThrottleInput;
        BackfireTel.Gear = Powertrain.Gear;
        BackfireTel.PhysicsShiftCut = float(FMath::Clamp(1. - Powertrain.ShiftCut, 0., 1.));
        BackfireTel.PhysicsBlip = float(Powertrain.ShiftBlip);
        BackfireTel.TurboBoostNorm = TireState.Profile.bTurbocharged
            ? float(FMath::Clamp(FMath::IsFinite(Powertrain.TurboBoostNorm) ? Powertrain.TurboBoostNorm : 0., 0., 1.))
            : 0.0f;
        BackfireTel.bPhysicsGearbox = true;
        BackfireTel.bPhysicsLimiter = Powertrain.bLimiterActive;
        BackfireTel.bAllowOverrunPops = !bStartHold;
        FVector CamWorldPos = Position;
        if (const APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr)
        {
            if (PC->PlayerCameraManager)
            {
                CamWorldPos = PC->PlayerCameraManager->GetCameraLocation();
            }
        }
        const float DistToCamCm = float(FVector::Dist(Body->GetActorLocation(), CamWorldPos));
        const FVector CamLocalPos = Body->GetActorTransform().InverseTransformPosition(CamWorldPos);
        Body->UpdateExhaustBackfire(BackfireTel, Dt, DistToCamCm, &CamLocalPos);
    }

    if (Contacts != 4) ++LostContactFrames;
    PreviousSlip = MaxSlip;
    if (!bStartHold)
    {
        RaceStats.Record(Dt, Lap.Count, Road.Along * .01, Speed, ThrottleInput, BrakeInput, SteeringInput,
            Racer->LastTelemetry, CurrentRacecraftState,
            IsValid(Circuit) ? Circuit->GetDescriptor().TelemetryZones : nullptr);
    }
    if (Lap.Count != PreviousCount)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR AI[%s] lap=%d time=%.3f s maxKph=%.1f maxError=%.3f m contactLoss=%d"),
            *DriverIdentity.ShortCode, Lap.Count, Lap.Last, PeakSpeed, MaxDeviation * .01, LostContactFrames);
    }
}
