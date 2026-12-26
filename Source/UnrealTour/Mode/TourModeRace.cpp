#include "../TourMode.h"
#include "TourModeInternal.h"
#include "../Audio/TourAudioComponent.h"
#include "../Rendering/TourLookDev.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourVehicleRegistry.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "../Vehicle/Physics/TourSteering.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/BoxComponent.h"
#include "Components/DecalComponent.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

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
    LostContactFrames = 0; MaxDeviation = 0.; PeakSpeed = 0.;
    PeakThrottle = PeakBrake = Leftmost = Rightmost = 0.f;
    LastProgress = StalledSeconds = 0.;
    LastKerb = 0.;
    LastSoundFrame = {};
    RacecraftMemory = {};
    CurrentRacecraftState = TourRace::ERacecraftState::FreeAir;
    RaceStats.Reset();
    Settings = SessionSettings;
    ActiveGridSlot = Slot;
    DriverIdentity = Slot.Identity;
    if (SessionOwner)
    {
        Circuit = SessionOwner->Circuit;
        Route = SessionOwner->Route;
        ActiveRaceMode = SessionOwner->ActiveRaceMode;
        Menu = SessionOwner->Menu;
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
            Body->SetPaintVariant(Paint->Color, Paint->Metallic, Paint->Roughness, Paint->Coat, Paint->CoatRoughness);
            DriverIdentity.AccentColor = Paint->Color;
        }
    }
    const bool bLegacy = FParse::Param(FCommandLine::Get(), TEXT("TourLegacy"));
    bUltra = Body && (bGT3 || (!Body->IsKestrel() && !bLegacy));
    Instruments.ResetRun();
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

void ATourDriver::FinalizeParticipantAiPlan()
{
    const TourDrive::FVehicleEnvelope CarEnv = BuildCurrentVehicleEnvelope();
    const TourDrive::EAIDifficulty Diff = TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty);
    Racer.Emplace().Plan(Route, CarEnv, SpeedCap, Diff, DriverIdentity.Personality);

    UE_LOG(LogTemp, Display, TEXT("TOUR RACE participant car=%d grid=P%d driver=%s vehicle=%s paint=%s personality=%s station=%.1f m lat=%.2f m"),
        DriverIdentity.CarIndex, DriverIdentity.GridSlot + 1, *DriverIdentity.DisplayName, *DriverIdentity.VehicleId,
        *DriverIdentity.PaintId, TourDrive::PersonalityName(DriverIdentity.Personality),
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
    PlanBatch.Reserve(GridSpec.Num() - 1);
    const TourDrive::EAIDifficulty Diff = TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty);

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
        PlanBatch.Add(Req);
    }

    // Solve all unique uncached TUMFTM QP + TourAICircuitTopology plans concurrently across worker threads.
    TourDrive::FRacingDriver::PrewarmPlansBatch(Route, PlanBatch);
    for (ATourDriver* Car : SpawnedCars)
    {
        if (IsValid(Car)) Car->FinalizeParticipantAiPlan();
    }

    UpdateRaceSession(1.f / 60.f);
    UE_LOG(LogTemp, Display, TEXT("TOUR RACE GRID ready mode=%s cars=%d"),
        *TourMenu::RaceModeId(ActiveRaceMode), RaceCars.Num());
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

void ATourDriver::SetFocusCar(int32 Index)
{
    if (RaceCars.Num() <= 0) return;
    const int32 Clamped = TourMenu::WrapIndex(Index, RaceCars.Num());
    if (Clamped == FocusCarIndex) return;
    if (!IsValid(RaceCars[Clamped])) return;
    FocusCarIndex = Clamped;
    const FTourChaseCamera::EView PreservedView = Chase.View;
    Chase.Reset();
    Chase.View = PreservedView;
    if (APlayerController* PC = Cast<APlayerController>(GetController()))
        if (PC->PlayerCameraManager)
            PC->PlayerCameraManager->SetGameCameraCutThisFrame();
    if (DriveSound) DriveSound->ResetDrive();
    LastAudioRivalIndices.Reset();
    if (ATourDriver* FocusMut = GetFocusedCarMutable())
        FocusMut->Instruments.ResetHudVisualHistory();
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

void ATourDriver::UpdateRaceSession(float Dt)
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
        const auto Proj = Route.Project(FVector2D(Pos));
        CarEdges[I] = Proj.Edge;
        St.StationM = Proj.Along * .01;
        St.LateralM = FVector2D::CrossProduct(Proj.Tangent, FVector2D(Pos) - Proj.Point) * .01;
        St.SpeedMps = FMath::Max(0., FVector2D(Vel) | Proj.Tangent);
        const double CarMassKg = Car->bUltra ? Car->TireState.Profile.MassKg : TourModeInternal::LegacyCarMassKg;
        St.AccelMps2 = (Car->Powertrain.AppliedDriveN - Car->Powertrain.BrakeN - Car->Powertrain.DragN) / FMath::Max(100., CarMassKg);
        St.GridLateralOffsetM = Car->ActiveGridSlot.LateralOffsetM;
        St.RaceElapsedS = RaceElapsedS;
        const FVector Ext = Car->Chassis->GetScaledBoxExtent() * .01;
        St.HalfLengthM = FMath::Max(1.8, Ext.X);
        St.HalfWidthM = FMath::Max(.85, Ext.Y);
        St.LapCount = Car->Lap.Count;
        St.LapGoal = Car->AutoLapGoal;
        St.LapProgressM = Car->Lap.Progress * .01;
        St.TotalProgressM = Car->Lap.Count * TrackLengthM + St.LapProgressM;
        St.bLapValid = Car->Lap.bValid;
        St.bRecovering = Car->bRecovering;
        St.bStartHold = bStartHold;
        St.RacecraftState = bStartHold ? TourRace::ERacecraftState::FreeAir : Car->CurrentRacecraftState;
    }

    TourRace::ComputeStandings(CarTrackStates, CarIdentities, Standings, TrackLengthM);

    for (int32 I = 0; I < RaceCars.Num(); ++I)
    {
        ATourDriver* Car = RaceCars[I].Get();
        if (!IsValid(Car) || !Car->Racer) continue;
        if (bStartHold)
        {
            Car->Racer->ResetForStandingStart();
            Car->RacecraftMemory = {};
            Car->CurrentRacecraftState = TourRace::ERacecraftState::FreeAir;
            CarTrackStates[I].RacecraftState = TourRace::ERacecraftState::FreeAir;
            continue;
        }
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
        const TourRace::FRacecraftDecision Decision = TourRace::EvaluateRacecraft(
            CarTrackStates[I], CarTrackStates, TrackLengthM, HalfWM, PlanLatM, UpcomingK,
            Car->Racer->PersonalityProfile, Dt, Car->RacecraftMemory, &Preview);
        Car->Racer->SetRacecraftInput(Decision.DriverInput);
        Car->CurrentRacecraftState = Decision.State;
        CarTrackStates[I].RacecraftState = Decision.State;

        bool bHasCloseRearThreat = false;
        double RearThreatLatM = CarTrackStates[I].LateralM;
        double BestRearGapM = 20.0;
        for (int32 J = 0; J < CarTrackStates.Num(); ++J)
        {
            if (J == I) continue;
            const double Ds = TourRace::WrapStationDeltaM(CarTrackStates[I].StationM, CarTrackStates[J].StationM, TrackLengthM);
            if (Ds < 0.0)
            {
                const double GapM = FMath::Abs(Ds) - (CarTrackStates[I].HalfLengthM + CarTrackStates[J].HalfLengthM);
                if (GapM >= 0.0 && GapM < BestRearGapM)
                {
                    BestRearGapM = GapM;
                    bHasCloseRearThreat = true;
                    RearThreatLatM = CarTrackStates[J].LateralM;
                }
            }
        }
        Car->RaceStats.RecordRacecraftDecision(Dt, Decision, GetCarRank(I), CarTrackStates[I].TotalProgressM,
            CarTrackStates[I].LateralM, CarTrackStates[I].AccelMps2, bHasCloseRearThreat, RearThreatLatM);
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
        if (!Car->Lap.bValid || Car->Collisions > 0 || Car->SevereCarCollisions > 0
            || Car->LostContactFrames > 0 || Car->MaxDeviation >= 600.)
            bAnyFailed = true;
    }
    const bool bTimedOut = GetRaceElapsedSeconds() > 420. * AutoLapGoal;
    if (!bAllDone && !bAnyFailed && !bTimedOut) return;

    bMultiCarFinished = true;
    bool bOk = bAllDone && !bAnyFailed && !bTimedOut;
    for (int32 I = 0; I < RaceCars.Num(); ++I)
    {
        const ATourDriver* Car = RaceCars[I].Get();
        if (!IsValid(Car)) continue;
        const auto& S = Car->RaceStats;
        const bool bCarControls = Car->PeakThrottle > .5f && Car->PeakBrake > .05f
            && Car->Leftmost < -.05f && Car->Rightmost > .05f;
        if (!bCarControls) bOk = false;
        UE_LOG(LogTemp, Display,
            TEXT("TOUR MULTI AI CAR[%d] rank=%d driver=%s personality=%s laps=%d last=%.3fs best=%.3fs maxKph=%.1f maxErr=%.2fm contactLoss=%d walls=%d carContacts=%d severe=%d trailFrac=%.3f trailShare=%.3f steerRms=%.3f abbeyBrk=%.1fm brookBrk=%.1fm brookMin=%.1f stoweBrk=%.1fm stoweMin=%.1f stoweExit=%.1f rcActive=%d sideBySide=%d overtake=%d defend=%d offComp=%d maxRcOff=%.2fm"),
            I, GetCarRank(I), *Car->DriverIdentity.DisplayName, TourDrive::PersonalityName(Car->DriverIdentity.Personality),
            Car->Lap.Count, Car->Lap.Last, Car->Lap.Best, Car->PeakSpeed, Car->MaxDeviation * .01,
            Car->LostContactFrames, Car->Collisions, Car->CarContacts, Car->SevereCarCollisions,
            S.TrailBrakeFraction(), S.MeanTrailBrakeShare(), S.SteerRateRms(),
            S.AbbeyBrakeStartM, S.BrooklandsBrakeStartM, S.BrooklandsMinKph < 900. ? S.BrooklandsMinKph : 0.,
            S.StoweBrakeStartM, S.StoweMinKph < 900. ? S.StoweMinKph : 0., S.StoweExitKph,
            S.RacecraftActiveSamples, S.SideBySideSamples, S.OvertakeSamples, S.DefendSamples,
            S.OffLineCompSamples, S.MaxRacecraftOffsetAbsM);
        UE_LOG(LogTemp, Display,
            TEXT("TOUR MULTI AI3 CAR[%d] passes=%d sbsSec=%.2f defMax=%.2fm defThr=%d def125=%d fiaViol=%d fiaBlk=(mub:%d,2m:%d,dive:%d,3w:%d) O=(%d,%d,%d,%d,%d,%d) D=(%d,%d,%d,%d) dirtyEsc=%d"),
            I, S.CompletedPasses, S.SideBySideSeconds, S.MaxDefendShiftM, S.ThreatenedDefenseSamples,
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
            S.ManeuverActivationCount(TourAI::EManeuverType::DirtyAirEscape));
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
    const TourDrive::FProjection Road = Route.Project(FVector2D(Position));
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

    const bool bStartHold = IsStartHoldActive();
    const auto& Layout = Body->Layout();
    float Input = 0.f, Pedal = 0.f, Brake = 0.f;
    const bool bShiftActive = bGT3 && (TireState.ShiftBlipTimer > 0. || TireState.ShiftEngageTimer > 0.);
    if (bStartHold)
    {
        const TourStart::FTourStartSequenceState& StartState = GetStartSequence();
        Input = 0.f;
        Brake = 0.f;
        Pedal = TourDrive::ComputeGridLaunchRevPedal(
            StartState.Phase, StartState.ElapsedS, StartState.LitRedLights,
            DriverIdentity.CarIndex, DriverIdentity.Personality);
        TargetSpeed = 0.;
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
        Racer->SetSurfaceFeedback(CarGravelFrac, Powertrain.MaxTireDebris);
        Racer->Drive(Dt, Road.Edge, FVector2D(Position), FVector2D(Forward), FVector2D(Velocity),
            Chassis->GetPhysicsAngularVelocityInRadians().Z, PreviousSlip, Layout.Rear, Layout.Base(),
            Limit, Input, Pedal, Brake, TargetSpeed, bShiftActive);
        PeakThrottle = FMath::Max(PeakThrottle, Pedal);
        PeakBrake = FMath::Max(PeakBrake, Brake);
        PeakSpeed = FMath::Max(PeakSpeed, Speed);
        MaxDeviation = FMath::Max(MaxDeviation, Road.Distance);
    }

    // Single-stage steering bandwidth is owned by FRacingDriver (eliminates 7 Hz double lag).
    Steer = Input * Limit;
    ThrottleInput = Pedal;
    BrakeInput = Brake;
    SteeringInput = FMath::Clamp(Steer / Limit, -1.f, 1.f);
    bRunning = !bStartHold && (bRunning || Pedal > .05f || Speed > 1.);
    const bool OnRoad = UpdateCarTrackLimits(Dt, Position, Forward, Road.Edge, bRunning && !bStartHold);
    const int32 PreviousCount = Lap.Count;
    const double PreviousLapProgress = Lap.Progress;
    if (bRunning && !bStartHold)
    {
        Lap.Advance(Dt, Road.Along, Route.Length, OnRoad);
        if (Lap.Count != PreviousCount || Lap.Progress + Route.Length * .5 < PreviousLapProgress)
            TrackLimits.Reset();
    }
    if (!bStartHold)
    {
        Leftmost = FMath::Min(Leftmost, SteeringInput);
        Rightmost = FMath::Max(Rightmost, SteeringInput);
        if (Lap.Count != PreviousCount || Lap.Progress >= LastProgress + 200.)
        {
            LastProgress = Lap.Progress;
            StalledSeconds = 0.;
        }
        else StalledSeconds += Dt;
        if (!Lap.bValid || Position.Z < Route.FallOutFloorZCm() || StalledSeconds > 5.)
        {
            if (!bRecovering)
            {
                UE_LOG(LogTemp, Warning, TEXT("TOUR AI[%s] recovery station=%.1f m error=%.2f m stalled=%.2f s"),
                    *DriverIdentity.ShortCode, Road.Along * .01, Road.Distance * .01, StalledSeconds);
                Instruments.ResetHudVisualHistory();
            }
            bRecovering = true;
            Lap.bValid = false;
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
    const float Wetness = float((TireState.bBrakePackage && TireState.BrakeControllerConfig.bWetMode) ? 1. : 0.);
    const bool bInMultiCarRace = (SessionOwner && SessionOwner->GetRaceCarCount() > 1) || RaceCars.Num() > 1;
    const double ActiveDraft = (!bStartHold && Racer && bInMultiCarRace) ? Racer->GetActiveAeroDraft() : 0.;
    TireState.AeroDraft = ActiveDraft;
    const double LatAccelMps2Pre = Chassis->GetPhysicsAngularVelocityInRadians().Z * Velocity.Size2D();
    const int32 AdvisoryShift = (!bStartHold && bGT3 && Racer)
        ? Racer->ComputeAdvisoryShift(Road.Edge, Velocity.Size2D(), Brake, LatAccelMps2Pre,
            TireState.Gear, TireState.Profile.WheelRadiusM, TireState.Profile.FinalDrive,
            TireState.Profile.GearRatios, 6, TireState.Profile.RedlineRpm, bShiftActive)
        : 0;
    TourContact::FControls ParticipantControls{Pedal, Brake, Steer, GripScale, Wetness, 0};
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

    // Populate live HUD & audio telemetry snapshot for spectator focus switching.
    UpdateCarInstruments(Dt, Forward, Velocity, BodyKg, Pedal, false);
    Instruments.UpdateSplit(Lap, Route.Length);
    BuildCarSoundFrame(Sound);
    LastSoundFrame = Sound;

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
