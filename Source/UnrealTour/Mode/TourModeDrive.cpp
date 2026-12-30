#include "../TourMode.h"
#include "../TourDisplay.h"
#include "../Audio/TourAudioComponent.h"
#include "../Rendering/TourExhaustBackfire.h"
#include "../Rendering/TourWeatherSubsystem.h"
#include "TourModeInternal.h"
#include "../AI/TourAISpatialField.h"
#include "../Menu/TourInputGlyphs.h"
#include "../Track/CircuitLayout.h"
#include "../Track/TourTrack.h"
#include "../Track/TourTrackWetness.h"
#include "../Vehicle/TourCarBody.h"
#include "../Vehicle/TourSuspension.h"
#include "../Vehicle/Physics/TourAero.h"
#include "../Vehicle/Physics/TourBrakeHardware.h"
#include "../Vehicle/Physics/TourBrakeModes.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "../Vehicle/Physics/TourSteering.h"
#include "../Vehicle/Physics/TourVehicle.h"
#include "../Vehicle/Physics/TourWetPhysics.h"
#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "GameFramework/PlayerController.h"
#include "GameFramework/PlayerInput.h"
#include "GenericPlatform/GenericWindow.h"
#include "Misc/App.h"
#include "Widgets/SWindow.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "../TourGroundCheck.h"
#endif

namespace TourModeDriveInternal
{
    // [Tuned] HUD/telemetry presentation-only ABS & TC steering pulse overlay constants
    // (physics & 960 Hz DirectInput8 FFB channel are unaffected).
    inline constexpr double HudAbsPulseDutyMin  = 0.15; // dimensionless, minimum ABS pulse duty clamp
    inline constexpr double HudAbsPulseBaseHz   = 5.0;  // Hz, base HUD ABS pulse frequency
    inline constexpr double HudAbsPulseSpanHz   = 9.0;  // Hz, HUD ABS pulse frequency span with duty
    inline constexpr double HudAbsPulseGain     = 0.08; // dimensionless, normalized ABS pulse amplitude
    inline constexpr double HudTcPulseHz        = 18.0; // Hz, HUD TC wheelspin pulse frequency
    inline constexpr double HudTcPulseGain      = 0.02; // dimensionless, normalized TC pulse amplitude

    // AI 4.3 Wave 2 (P1-04): Deleted legacy Silverstone-hardcoded BenchmarkTargetKph completely!
    // Unified SharedHighBrakePlan-grounded safe cruise/benchmark speed helper (zero track-ID hardcoding).
    double SampleUnifiedSafePlanKph(
        const TourBrakePlanner::FRouteBrakePlan& Plan,
        const TourDrive::FRoute& Route,
        double RoadAlongCm,
        double SpeedMps,
        double MaxKph)
    {
        TourAI::FCooldownCruiseInput CIn;
        CIn.Route = &Route;
        CIn.SharedPlan = Plan.IsValid() ? &Plan : nullptr;
        CIn.RoadAlongCm = RoadAlongCm;
        CIn.SpeedMps = SpeedMps;
        CIn.MaxCruiseSpeedKph = MaxKph;
        return TourAI::FTourAILongitudinalArbitrator::EvaluateCooldownCruise(CIn).SafeCornerSpeedKph;
    }
}

void ATourDriver::InitHardwareWheelDevice()
{
    if (bParticipantCar || !ContactSim || !ShouldEnableHardwareWheel(IsManualDrive())) return;
    if (WheelDevice) { WheelDevice->Shutdown(); WheelDevice.Reset(); }
    WheelDevice = MakeUnique<FTourWheelDevice>();
    SyncWheelDeviceConfig();
    void* NativeHwnd = nullptr;
    if (GEngine && GEngine->GameViewport && GEngine->GameViewport->GetWindow().IsValid())
    {
        TSharedPtr<FGenericWindow> NativeWin = GEngine->GameViewport->GetWindow()->GetNativeWindow();
        if (NativeWin.IsValid()) NativeHwnd = NativeWin->GetOSWindowHandle();
    }
    WheelDevice->Initialize(NativeHwnd, ContactSim->GetFfbChannel(), IsManualDrive());
}

void ATourDriver::SyncWheelDeviceConfig()
{
    if (!WheelDevice) return;
    FTourWheelAxisConfig Cfg = WheelDevice->GetAxisConfig();
    Cfg.WheelRotationDeg = double(Settings.WheelRotationDeg);
    WheelDevice->SetAxisConfig(Cfg);
}

void ATourDriver::StopGamepadHaptics()
{
    HapticsState.Reset();
    PendingImpactDeltaVMps = 0.;
    if (!bHapticsActive) return;
    bHapticsActive = false;
    APlayerController* PC = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
    for (int32 Ch = 0; Ch < 4; ++Ch)
    {
        if (PC && HapticsHandles[Ch] != 0)
        {
            PC->PlayDynamicForceFeedback(0.f, 0.f, Ch == 0, Ch == 1, Ch == 2, Ch == 3,
                EDynamicForceFeedbackAction::Stop, HapticsHandles[Ch]);
        }
        HapticsHandles[Ch] = 0;
    }
}

void ATourDriver::UpdateGamepadHaptics(APlayerController* PC, float Dt, int32 Contacts,
    const TourUltra::FContact (&Patches)[4])
{
    if (bParticipantCar || !PC) return;
    const bool bWheelConnected = WheelDevice && WheelDevice->IsConnected();
    const float FinishHapticsGain = FMath::Clamp(FinishPresentation.HapticsGain, 0.f, 1.f);
    const float CrossingPulse = FMath::Clamp(FinishPresentation.CrossingPulseIntensity, 0.f, 1.f);
    const bool bFinishMuted = (FinishHapticsGain <= 0.005f && CrossingPulse <= 0.005f);
    const bool bSuppress = !Settings.bGamepadHaptics ||
        Settings.FfbGain <= TourHaptics::Defaults::MinActiveGain ||
        bFinishMuted ||
        GIsAutomationTesting || FApp::IsUnattended() || !FApp::CanEverRender() ||
        !IsManualDrive() || bMenu || IsSettingsOpen() || IsPauseMenuOpen() || !FApp::HasFocus() || bWheelConnected;
    if (bSuppress)
    {
        StopGamepadHaptics();
        return;
    }
    TourHaptics::FHapticsConfig Cfg;
    Cfg.bEnabled = Settings.bGamepadHaptics;
    Cfg.MasterGain = Settings.FfbGain * double(FinishHapticsGain);
    TourHaptics::FHapticsInput In;
    In.SpeedMps = Speed / 3.6;
    In.Contacts = Contacts;
    In.PeakSlipAngleRad = TourHaptics::ResolveFrontPeakSlipAngleRad(
        TireState.bUseTireMF62 && !bPhysicsCompat,
        Powertrain.Wheel[0].EffectiveAlphaPeakDeg,
        Powertrain.Wheel[1].EffectiveAlphaPeakDeg,
        Patches[0].LoadN,
        Patches[1].LoadN,
        TireState.Params.PeakSlipAngle);
    for (int32 I = 0; I < 4; ++I)
    {
        In.WheelLoadN[I] = Patches[I].LoadN;
        In.WheelSlipAngleRad[I] = Patches[I].SlipAngleRad;
        In.WheelSlipMeasured[I] = Powertrain.Wheel[I].WheelSlipMeasured;
        In.WheelHeightRangeM[I] = ContactSim ? ContactSim->PatchInfo[I].HeightRangeM : 0.;
        In.WheelKerbFraction[I] = ContactSim ? ContactSim->PatchInfo[I].KerbFraction : 0.;
        In.WheelGravelFraction[I] = ContactSim ? ContactSim->PatchInfo[I].GravelFraction : Patches[I].GravelFraction;
        In.WheelGrassFraction[I] = ContactSim ? ContactSim->PatchInfo[I].GrassFraction : Patches[I].GrassFraction;
        In.WheelAbsDuty[I] = Powertrain.Wheel[I].BrakeAbsDuty;
        In.WheelAbsCycles[I] = Powertrain.Wheel[I].BrakeAbsCycles;
        In.WheelAbsValveState[I] = TireState.BrakeControllerState.Abs[I].ValveState;
        In.bWheelLocked[I] = Powertrain.Wheel[I].bWheelLocked;
        In.WheelBurnout[I] = double(WheelSlipState[I].BurnoutIntensity);
        In.WheelDrift[I] = double(WheelSlipState[I].DriftIntensity);
        In.WheelLockup[I] = double(WheelSlipState[I].LockupIntensity);
        In.WheelGravelDust[I] = double(WheelSlipState[I].GravelDustIntensity);
        In.WheelVSlipLonMps[I] = double(WheelSlipState[I].VSlipLonMps);
        In.WheelOmegaRad[I] = double(WheelSlipState[I].WheelOmegaRad);
        In.WheelWaterDepthMm[I] = Powertrain.Wheel[I].WaterDepthMm;
        In.WheelHydroplane[I] = Powertrain.Wheel[I].HydroplaneFactor;
        In.WheelFlatspot[I] = TireState.BrakeSurfaceState.Flatspot[I];
        In.WheelModalRms[I] = TireState.WheelModalState.WheelModalRms[I];
    }
    In.KerbVerticalForceN = ContactSim ? ContactSim->Ledger.Kerb.Z : 0.;
    In.FloorVerticalForceN = ContactSim ? ContactSim->Ledger.Floor.Z : 0.;
    In.AssistDriveCut = Powertrain.AssistDriveCut;
    In.bAbsActive = Powertrain.bBrakeAbsActive;
    In.bTcActive = Powertrain.bAssistTcActive;
    // Wave 2A: consume Physics-Thread FTourCollisionEvent strictly read-only (zero mutation
    // of LastCollisionEvent so Camera Wave 2B and Audio Wave 2C read identical telemetry).
    In.VehicleMassKg = bUltra ? TireState.Profile.MassKg : TourModeInternal::LegacyCarMassKg;
    In.CollisionEvent = GetLastCollisionEvent();
    // Legacy NotifyHit DeltaV fallback runs only on non-ContactSim paths to avoid double-triggering.
    In.ImpactDeltaVMps = (!In.CollisionEvent.bValid && !ContactSim.IsValid()) ? PendingImpactDeltaVMps : 0.;
    PendingImpactDeltaVMps = 0.;
    In.bSuppressOutput = false;

    TourHaptics::FHapticsOutput Out = TourHaptics::Step(In, double(Dt), Cfg, HapticsState);
    if (CrossingPulse > 0.005f)
    {
        const float PulseAmp = FMath::Clamp(CrossingPulse * float(Settings.FfbGain), 0.f, 0.55f);
        Out.LeftLarge  = FMath::Max(Out.LeftLarge,  PulseAmp * 0.72f);
        Out.RightLarge = FMath::Max(Out.RightLarge, PulseAmp * 0.72f);
        Out.LeftSmall  = FMath::Max(Out.LeftSmall,  PulseAmp * 0.90f);
        Out.RightSmall = FMath::Max(Out.RightSmall, PulseAmp * 0.90f);
    }
    if (Out.IsZero() && !bHapticsActive) return;
    const float ChVal[4] = { Out.LeftLarge, Out.LeftSmall, Out.RightLarge, Out.RightSmall };
    for (int32 Ch = 0; Ch < 4; ++Ch)
    {
        if (HapticsHandles[Ch] == 0)
        {
            HapticsHandles[Ch] = PC->PlayDynamicForceFeedback(ChVal[Ch], -1.f,
                Ch == 0, Ch == 1, Ch == 2, Ch == 3, EDynamicForceFeedbackAction::Start, 0);
        }
        else
        {
            HapticsHandles[Ch] = PC->PlayDynamicForceFeedback(ChVal[Ch], -1.f,
                Ch == 0, Ch == 1, Ch == 2, Ch == 3, EDynamicForceFeedbackAction::Update, HapticsHandles[Ch]);
        }
    }
    bHapticsActive = true;
}

void ATourDriver::PoseWheels(UWorld* World, ELevelTick TickType, float Dt)
{
    if (GetWorld() != World || !IsValid(Body)) return;
    if (TickType == LEVELTICK_PauseTick) return;
    if (ContactSim) ContactSim->Finish(Dt);
    if (ManualLog.Pending > 0.f)
    {
        RecordManual(TEXT("sample"), ManualLog.Pending, ContactSim->Contacts, ContactSim->Slip);
        ManualLog.Pending = 0.f;
    }
    // Chaos has advanced the mounts since force evaluation. Drive wheel hub
    // pose along chassis-local Up from Step 12 UnsprungZ (compliant 45 kg hub
    // + 220 kN/m tire carcass) bounded by vehicle wheel-arch bump limits,
    // eliminating both raw world-Z kerb snapping and Raidillon +16.8% slope
    // fore-aft arch drift. Render static + wishbone dynamic camber per vehicle.
    const auto& Layout = Body->Layout();
    const auto& CarSpec = Vehicle();
    const FTransform ChassisTx = GetActorTransform();
    const FTransform BodyTx = Body->GetActorTransform();
    const bool bUseUnsprungPose = bUltra && !bPhysicsCompat && ContactSim && TireState.bUnsprungDynamics;
    const auto& SuspLut = bGT3 ? TourContact::GetSuspensionLutForVehicle(CarSpec.Model) : TourContact::GetSuspensionLut();
    for (int32 I = 0; I < 4; ++I)
    {
        const double ArchBumpMaxM = (I < 2) ? CarSpec.VisualArchBumpMaxFrontM : CarSpec.VisualArchBumpMaxRearM;
        double RefContactZCm = 0.;
        bool bHaveUnsprung = bUseUnsprungPose && TireState.UnsprungInitialized[I] && FMath::IsFinite(TireState.UnsprungZ[I]);
        if (bHaveUnsprung)
        {
            RefContactZCm = TireState.UnsprungZ[I] * 100.;
        }
        else
        {
            const FVector Mount = ChassisTx.TransformPosition(Layout.Axle(I));
            FHitResult Hit;
            float Travel = -12.f;
            TourDrive::SampleWheel(Circuit, Mount, Hit, Travel);
            RefContactZCm = Mount.Z - 50. + double(Travel);
        }
        const TourDrive::FVisualWheelPose Pose = TourDrive::ComputeVisualWheelPose(
            Layout, I, ChassisTx, RefContactZCm, ArchBumpMaxM, TourVehicle::TravelLimit);
        const FVector HubWorld = ChassisTx.TransformPosition(Pose.ChassisLocalHubCm);
        float VisualCamberDeg = float(I < 2 ? CarSpec.StaticFrontCamberDeg : CarSpec.StaticRearCamberDeg);
        if (CarSpec.bRenderDynamicCamber && !bPhysicsCompat)
        {
            double CDeltaRad = 0., TDeltaRad = 0.;
            SuspLut.Eval(I, Pose.ClampedTravelM, CDeltaRad, TDeltaRad);
            VisualCamberDeg += float(FMath::RadiansToDegrees(CDeltaRad));
        }
        Body->SetWheelPose(I, I < 2 ? Steer : 0.f, Spin[I], BodyTx.InverseTransformPosition(HubWorld), VisualCamberDeg);
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (GroundCheck) GroundCheck->Measure(World, TickType, Dt);
#endif
}

TourDrive::FTrackLimitsSample ATourDriver::UpdateCarTrackLimitsDetailed(float Dt, const FVector& Position, const FVector& Forward, int32 NearEdge, bool bActive)
{
    TourDrive::FTrackLimitsSample Sample;
    if (!bActive || !Body || Route.Length <= 0.)
    {
        TrackLimits.Reset();
        return Sample;
    }
    const auto& Layout = Body->Layout();
    double WheelExcessCm[4] = {0., 0., 0., 0.};
    const FVector2D Pos2D(Position.X, Position.Y);
    const FVector2D Fwd2D = FVector2D(Forward.X, Forward.Y).GetSafeNormal();
    const FVector2D Right2D(-Fwd2D.Y, Fwd2D.X);
    const double LongOff[4] = {Layout.Front, Layout.Front, -Layout.Rear, -Layout.Rear};
    const double LatOff[4] = {-Layout.HalfTrack, Layout.HalfTrack, -Layout.HalfTrack, Layout.HalfTrack};
    const double KerbWidth = Route.Survey.IsValid() ? Route.Survey->KerbStyle.WidthCm : TourDrive::FTrackLimits::KerbWidthCm;
    // Item 295 (T1.7): Wheels sit within ~2.5 m of the already-projected car NearEdge, so a tight
    // +/-6-edge window (~12 m @ 2 m spacing) finds the bit-identical closest segment ~3.8x faster.
    constexpr int32 WheelProjectRadius = 6;
    for (int32 I = 0; I < 4; ++I)
    {
        const FVector2D WheelPos = Pos2D + Fwd2D * LongOff[I] + Right2D * LatOff[I];
        const auto WP = Route.Project3D(FVector(WheelPos.X, WheelPos.Y, Position.Z), NearEdge, WheelProjectRadius);
        const double HalfW = Route.HalfWidthAtEdge(WP.Edge);
        const double SignedAcross = FVector2D::CrossProduct(WP.Tangent, WheelPos - WP.Point);
        const double KerbProbe = SignedAcross >= 0. ? (HalfW + 0.5 * KerbWidth) : -(HalfW + 0.5 * KerbWidth);
        const bool bHasKerb = Route.KerbAt(WP.Along, KerbProbe, HalfW) > .05;
        const double LegalEdge = HalfW + (bHasKerb ? KerbWidth : 0.)
            + TourDrive::FTrackLimits::TireTreadHalfCm;
        WheelExcessCm[I] = WP.Distance - LegalEdge;
    }
    return TrackLimits.UpdateDetailed(Dt, WheelExcessCm);
}

bool ATourDriver::UpdateCarTrackLimits(float Dt, const FVector& Position, const FVector& Forward, int32 NearEdge, bool bActive)
{
    return UpdateCarTrackLimitsDetailed(Dt, Position, Forward, NearEdge, bActive).bOnTrack;
}

void ATourDriver::TickCarStewardAndLap(float Dt, const FVector& Position, const FVector& Velocity,
    const TourDrive::FProjection& Road, const TourDrive::FTrackLimitsSample& LimitsSample, bool bStewardActive)
{
    const FVector2D Pos2D(Position.X, Position.Y);
    double DrivenStep2DM = 0.0;
    if (bHasPrevStewardPos2D && Dt > 0.f)
    {
        const double RawStepM = (Pos2D - PrevStewardPos2D).Size() * 0.01;
        // Guard against single-tick teleport spikes while preserving real corner arcs.
        DrivenStep2DM = (RawStepM <= 120.0 * double(Dt) + 2.0) ? RawStepM : 0.0;
    }
    PrevStewardPos2D = Pos2D;
    bHasPrevStewardPos2D = true;

    double PeakGravel = 0.0;
    if (ContactSim)
    {
        for (int32 I = 0; I < 4; ++I)
            PeakGravel = FMath::Max(PeakGravel, ContactSim->PatchInfo[I].GravelFraction);
    }

    const double SignedLatM = FVector2D::CrossProduct(Road.Tangent, Pos2D - Road.Point) * 0.01;
    const double ForwardSpeedMps = FMath::Max(0.0, FVector2D(Velocity) | Road.Tangent);
    const double SignedCurvInvM = Route.SignedCurvatureAtEdge(Road.Edge);
    double PreviewSpeedMps = 0.0;
    if (Racer && Racer->Speed.IsValidIndex(Road.Edge))
    {
        PreviewSpeedMps = Racer->Speed[Road.Edge];
    }

    TourRaceRules::FStewardTickInput StewardIn;
    StewardIn.Dt = double(Dt);
    StewardIn.RaceElapsedS = GetRaceElapsedSeconds();
    StewardIn.TrackLengthM = Route.Length * 0.01;
    StewardIn.StationM = Road.Along * 0.01;
    StewardIn.LateralOffsetM = SignedLatM;
    StewardIn.SpeedMps = ForwardSpeedMps;
    StewardIn.TrackPreviewSpeedMps = PreviewSpeedMps;
    StewardIn.SignedCurvatureInvM = SignedCurvInvM;
    StewardIn.DrivenStep2DM = DrivenStep2DM;
    StewardIn.MinWheelExcessM = LimitsSample.MinExcessCm * 0.01;
    StewardIn.WheelsOutsideCount = LimitsSample.WheelsOutsideCount;
    StewardIn.PeakGravelFraction = PeakGravel;
    StewardIn.bFourWheelsOut = !LimitsSample.bOnTrack;
    StewardIn.bUsedTrackRecovery = false;
    StewardIn.bActive = bStewardActive && !bCarFinishedRace && !IsFinishSequenceActive() && !IsCheckeredBannerActive() && !IsRaceResultsOpen();

    const TourRaceRules::FStewardEvent Event = TrackLimitSteward.Tick(StewardIn);
    if (Event.Verdict != TourRaceRules::EStewardVerdict::None)
    {
        UE_LOG(LogTemp, Display, TEXT("TOUR STEWARD [%s] verdict=%s strike=%d +%.1fs total=%.1fs chord=%.1fm gain=%.2fs"),
            *DriverIdentity.ShortCode, TourRaceRules::VerdictName(Event.Verdict), Event.StrikeNumber,
            Event.PenaltyAddedS, Event.TotalPenaltyS, Event.ChordSavingsM, Event.EstTimeGainS);
    }

    const int32 PreviousCount = Lap.Count;
    const double PreviousLapProgress = Lap.Progress;
    const double PreviousBestLapS = Lap.Best;
    if (bStewardActive)
    {
        Lap.Advance(Dt, Road.Along, Route.Length, LimitsSample.bOnTrack, IsRaceCountingMode());
        if (Lap.Count != PreviousCount || Lap.Progress + Route.Length * 0.5 < PreviousLapProgress)
        {
            TrackLimits.Reset();
            TrackLimitSteward.OnLapCompleted();
        }
        // Qualifying (infinite hotlap) non-blocking 2.0 s Personal Best badge + subtle chime.
        if (!bParticipantCar && ActiveRaceMode == TourMenu::ERaceMode::Qualifying
            && Lap.Count != PreviousCount && Lap.bValid && Lap.Last > 0.01
            && (PreviousBestLapS <= 0.01 || Lap.Last < PreviousBestLapS - 1.e-4 || FMath::IsNearlyEqual(Lap.Last, Lap.Best, 1.e-4)))
        {
            QualifyingPbBanner.Trigger(Lap.Best);
            if (DriveSound)
            {
                DriveSound->TriggerStartTone(TourSound::EStartToneKind::NewBestLap, 0, 0.72f);
            }
            UE_LOG(LogTemp, Display, TEXT("TOUR QUALI NEW BEST LAP time=%.3fs lap=%d"), Lap.Best, Lap.Count);
        }
        const int32 Goal = GetActiveLapGoal();
        if (Goal > 0 && !bCarFinishedRace && Lap.Count >= Goal)
        {
            bCarFinishedRace = true;
            CarRawFinishTimeS = FMath::Max(0.01, GetRaceElapsedSeconds() - Lap.LastCrossOvershootS);
            UE_LOG(LogTemp, Display, TEXT("TOUR FINISH car=%d [%s] laps=%d rawTime=%.3fs penalty=+%.1fs"),
                DriverIdentity.CarIndex, *DriverIdentity.ShortCode, Lap.Count, CarRawFinishTimeS, GetTotalPenaltySeconds());
        }
    }
}

void ATourDriver::UpdateCarInstruments(float Dt, const FVector& Forward, const FVector& Velocity,
    double BodyKg, float Pedal, bool bUseChaseG)
{
    if (bUseChaseG)
    {
        Instruments.LongitudinalG = Chase.LongitudinalG;
        Instruments.LateralG = Chase.LateralG;
    }
    else
    {
        const double LongAccelMps2 = (Powertrain.AppliedDriveN - Powertrain.BrakeN - Powertrain.DragN) / FMath::Max(100., BodyKg);
        const double LatAccelMps2 = Chassis->GetPhysicsAngularVelocityInRadians().Z * Velocity.Size2D();
        Instruments.LongitudinalG = FMath::FInterpTo(Instruments.LongitudinalG, LongAccelMps2 / 9.81, double(Dt), 12.);
        Instruments.LateralG = FMath::FInterpTo(Instruments.LateralG, LatAccelMps2 / 9.81, double(Dt), 12.);
    }
    Instruments.BrakePressureFrontBar = Powertrain.BrakePressureFront;
    Instruments.BrakePressureRearBar = Powertrain.BrakePressureRear;
    Instruments.BrakePadFrontC = FMath::Max(Powertrain.Wheel[0].BrakePadC, Powertrain.Wheel[1].BrakePadC);
    auto ComputeAxleMaxFiniteTempC = [](double TempA, double TempB, bool& bOutValid) -> double
    {
        const bool bA = FMath::IsFinite(TempA);
        const bool bB = FMath::IsFinite(TempB);
        bOutValid = bA || bB;
        if (bA && bB) return FMath::Max(TempA, TempB);
        if (bA) return TempA;
        if (bB) return TempB;
        return 0.0;
    };
    Instruments.BrakeDiscFrontC = ComputeAxleMaxFiniteTempC(
        Powertrain.Wheel[0].BrakeDiscSurfaceC, Powertrain.Wheel[1].BrakeDiscSurfaceC,
        Instruments.bBrakeDiscFrontValid);
    Instruments.BrakeDiscRearC = ComputeAxleMaxFiniteTempC(
        Powertrain.Wheel[2].BrakeDiscSurfaceC, Powertrain.Wheel[3].BrakeDiscSurfaceC,
        Instruments.bBrakeDiscRearValid);
    Instruments.UpdateBrakeHeatHysteresis(/*bStale=*/false);
    Instruments.BrakeFluidC = FMath::Max(FMath::Max(Powertrain.Wheel[0].BrakeFluidC, Powertrain.Wheel[1].BrakeFluidC),
        FMath::Max(Powertrain.Wheel[2].BrakeFluidC, Powertrain.Wheel[3].BrakeFluidC));
    Instruments.BrakeFadeMin = Powertrain.BrakePadFadeMin;
    Instruments.bBrakeWarning = Powertrain.bBrakeWarning;
    Instruments.bBrakeAbs = Powertrain.bBrakeAbsActive;
    Instruments.bBrakeAssist = Powertrain.bBrakeAssistActive;
    Instruments.AbsMode = Powertrain.AbsMode ? Powertrain.AbsLevel : 0;
    Instruments.AssistPreset = Powertrain.AssistPreset;
    Instruments.LaunchStage = Powertrain.AssistLaunchStage;
    Instruments.bAssistTc = Powertrain.bAssistTcActive || Powertrain.AssistDriveCut > .01;
    Instruments.bAssistEsc = Powertrain.bAssistEscActive;
    Instruments.bAssistLaunch = Powertrain.bAssistLaunchActive;
    Instruments.bWheelLocked = Powertrain.WheelLockedCount > .5;
    Instruments.AssistDriveCut = Powertrain.AssistDriveCut;
    Instruments.AssistEscYawNm = Powertrain.AssistEscYawMomentNm;
    Instruments.AssistVectorBias = Powertrain.AssistVectorBias;
    Instruments.AssistLaunchScale = Powertrain.AssistLaunchScale;
    // P1/P2/P4 read-only electronics & assists HUD telemetry contract (Item 169 -> Item 170).
    const TourBrakeController::EAbsMode ActiveAbsMode = Powertrain.AbsMode
        ? static_cast<TourBrakeController::EAbsMode>(FMath::Clamp(Powertrain.AbsLevel, 0, int32(TourBrakeController::EAbsMode::Strong)))
        : TourBrakeController::EAbsMode::Off;
    Instruments.AbsModeIndex = int32(ActiveAbsMode);
    Instruments.AbsLabel = TourBrakeController::AbsModeLabel(ActiveAbsMode);
    Instruments.bAbsActive = Powertrain.bBrakeAbsActive;
    Instruments.AbsIntensity = FMath::Clamp(Powertrain.BrakeAbsIntensity, 0., 1.);
    Instruments.Tc1Level = bGT3 ? Powertrain.AssistTc1Level : 0.;
    Instruments.Tc2Level = bGT3 ? Powertrain.AssistTc2Level : 0.;
    Instruments.EtcsLevel = bGT3 ? 0. : Powertrain.AssistEtcsLevel;
    Instruments.bTcActive = Powertrain.bAssistTcActive;
    Instruments.bTcIgnitionCutPulse = Powertrain.bAssistTcIgnitionCutPulse;
    Instruments.TcIntensity = FMath::Clamp(Powertrain.AssistTcIntensity, 0., 1.);
    Instruments.EscLevel = Powertrain.AssistEscLevel;
    Instruments.bEscActive = Powertrain.bAssistEscActive;
    Instruments.bTorqueVectoringSupported = !bGT3;
    Instruments.TorqueVectoringLevel = bGT3 ? 0. : Powertrain.AssistVectorLevel;
    Instruments.bLaunchControlActive = Powertrain.bAssistLaunchActive;
    if (bGT3)
    {
        Instruments.Gear = Powertrain.Gear;
        Instruments.Rpm = Powertrain.EngineRpm > 0. ? Powertrain.EngineRpm : Powertrain.Rpm[0];
        Instruments.ClutchEngagement = Powertrain.ClutchEngagement;
        Instruments.ShiftCut = Powertrain.ShiftCut;
        Instruments.ShiftBlip = Powertrain.ShiftBlip;
        Instruments.bLimiterActive = Powertrain.bLimiterActive;
        Instruments.bOverRevProtected = Powertrain.bOverRevProtected;
    }
    else if (IsStartHoldActive() && Powertrain.EngineRpm > 0.)
    {
        Instruments.Gear = 1;
        Instruments.Rpm = Powertrain.EngineRpm;
        Instruments.ShiftBlip = 0.;
    }
    else
    {
        Instruments.UpdateGear(Velocity.Dot(Forward) * 3.6, Pedal);
        Instruments.ShiftBlip = 0.;
    }

    // HUD V3 read-only telemetry snapshot (same car, same frame; zero physics side effects).
    const double SafeDt = (Dt > 0.f && FMath::IsFinite(double(Dt))) ? double(Dt) : 0.;
    Instruments.VehicleId = Vehicle().Model;
    Instruments.SignedSpeedKph = Velocity.Dot(Forward) * 3.6;
    Instruments.SteerDeg = double(Steer);
    Instruments.RedlineRpm = (bGT3 && TireState.Profile.RedlineRpm > 0.) ? TireState.Profile.RedlineRpm : Instruments.DisplayRedline;
    Instruments.UpshiftRpm = (bGT3 && TireState.Profile.UpshiftRpm > 0.) ? TireState.Profile.UpshiftRpm : 0.;
    Instruments.DriveKW = Powertrain.DriveW * 0.001;
    Instruments.DCKW = Powertrain.DCWatts * 0.001;
    Instruments.BatterySocPct = FMath::Clamp(Battery.Soc * 100., 0., 100.);
    Instruments.bManualShiftMode = TireState.bManualShiftMode;
    Instruments.bManualShiftHold = TireState.ManualShiftHoldTimer > 0.;

    const bool bAbsArmed = TireState.bBrakePackage
        ? (Powertrain.AbsMode != 0)
        : TireState.BrakeSpec.bEnableAbs;
    const bool bAbsRawActive = Powertrain.bBrakeAbsActive
        || Powertrain.Wheel[0].bAbsActive || Powertrain.Wheel[1].bAbsActive
        || Powertrain.Wheel[2].bAbsActive || Powertrain.Wheel[3].bAbsActive;
    const bool bTcArmed = TireState.bAssists && Powertrain.AssistTcLevel > 1.e-6;
    const bool bTcRawActive = Powertrain.bAssistTcActive;
    Instruments.UpdateAidHold(SafeDt, bAbsArmed, bAbsRawActive, bTcArmed, bTcRawActive);
    Instruments.UpdateAlertTimers(SafeDt, Instruments.bWheelLocked, Lap.bValid, Lap.Elapsed);
    Instruments.UpdateShiftFlash(SafeDt, bGT3, Instruments.Gear);
    Instruments.UpdateHudAccel(SafeDt, Velocity, Forward);

    // Live ABS/TC/Blip pedal bar modulation snapshot (read-only; identical for Player & Spectate focus car).
    {
        double MeanAbsScale = 1.;
        if (bAbsArmed && bAbsRawActive)
        {
            auto SafeAbsScale = [](double V) -> double { return FMath::IsFinite(V) ? FMath::Clamp(V, 0., 1.) : 1.; };
            const double FrontScale = 0.5 * (SafeAbsScale(Powertrain.Wheel[0].AbsScale) + SafeAbsScale(Powertrain.Wheel[1].AbsScale));
            const double RearScale  = 0.5 * (SafeAbsScale(Powertrain.Wheel[2].AbsScale) + SafeAbsScale(Powertrain.Wheel[3].AbsScale));
            const double FrontShare = (FMath::IsFinite(Powertrain.BrakeEbdFrontShare)
                && Powertrain.BrakeEbdFrontShare > 0.1 && Powertrain.BrakeEbdFrontShare < 0.9)
                ? Powertrain.BrakeEbdFrontShare : 0.60;
            MeanAbsScale = FMath::Clamp(FrontShare * FrontScale + (1.0 - FrontShare) * RearScale, 0., 1.);
        }
        const double TcCutFrac = (bTcArmed && bTcRawActive && FMath::IsFinite(Powertrain.AssistTcCut))
            ? FMath::Clamp(Powertrain.AssistTcCut, 0., 1.)
            : 0.;
        const double BlipRaw = (bGT3 && FMath::IsFinite(Powertrain.ShiftBlip))
            ? FMath::Clamp(Powertrain.ShiftBlip, 0., 1.)
            : 0.;

        TourHudLayout::FTourPedalModulationInput PedalIn;
        PedalIn.RawBrakeInput = double(BrakeInput);
        PedalIn.RawThrottleInput = double(ThrottleInput);
        PedalIn.MeanAbsScale = MeanAbsScale;
        PedalIn.TcCutFraction = TcCutFrac;
        PedalIn.ShiftBlip = BlipRaw;
        PedalIn.bAbsArmed = bAbsArmed;
        PedalIn.bAbsActive = bAbsRawActive || (Instruments.AbsState == ETourAidState::Active);
        PedalIn.bTcArmed = bTcArmed;
        PedalIn.bTcActive = bTcRawActive || (Instruments.TcState == ETourAidState::Active);
        PedalIn.bTcIgnitionCutPulse = Powertrain.bAssistTcIgnitionCutPulse;
        PedalIn.bIsGT3 = bGT3;
        PedalIn.bStale = false;
        const TourHudLayout::FTourPedalModulationView PedalV = TourHudLayout::EvaluatePedalModulationView(PedalIn);

        Instruments.MeanAbsScale = MeanAbsScale;
        Instruments.EffectiveBrakeRatio = double(PedalV.EffectiveBrakeHeight);
        Instruments.EffectiveThrottleRatio = double(PedalV.EffectiveThrottleHeight);
        Instruments.ShiftBlipRatio = BlipRaw;
        Instruments.bAbsBarActive = PedalV.bAbsActive;
        Instruments.bTcBarActive = PedalV.bTcActive;
    }

    const bool bUseMF62ThreeZone = bGT3 && TireState.bUseTireMF62 && !TireState.bPhysicsCompat;
    const bool bThermalOn = bUltra && TireState.bThermal;
    for (int32 I = 0; I < 4; ++I)
    {
        auto& Snap = Instruments.TireDisplay[I];
        const auto& W = Powertrain.Wheel[I];
        const double PressureKPa = bThermalOn
            ? (bUseMF62ThreeZone
                ? W.TirePressureKPa
                : (W.TirePressureKPa > 0. ? W.TirePressureKPa : TireState.Tire[I].PressureKPa))
            : 0.;
        const double InInnerC = bUseMF62ThreeZone ? W.TireTempInnerC : W.TempC;
        const double InMidC = bUseMF62ThreeZone ? W.TireTempMidC : W.TempC;
        const double InOuterC = bUseMF62ThreeZone ? W.TireTempOuterC : W.TempC;
        const double InFlashC = bUseMF62ThreeZone ? W.TireFlashTempC : W.TempC;
        const bool bInFlashValid = bUseMF62ThreeZone && FMath::IsFinite(W.TireFlashTempC);
        const double OptLowC = bUseMF62ThreeZone ? TireState.Thermal3ZoneParams.OptimalLowC : TireState.Params.WindowLowC;
        const double OptHighC = bUseMF62ThreeZone ? TireState.Thermal3ZoneParams.OptimalHighC : TireState.Params.WindowHighC;
        Snap.UpdateThermalDisplay(SafeDt, bThermalOn, bUseMF62ThreeZone,
            InInnerC, InMidC, InOuterC, InFlashC, bInFlashValid, OptLowC, OptHighC);
        Snap.PressureKPa = PressureKPa;
        Snap.Wear = bThermalOn ? FMath::Clamp(W.Wear, 0., 1.) : 0.;
        const bool bHydroOk = FMath::IsFinite(W.HydroplaneFactor) && W.HydroplaneFactor >= 0.0 && W.HydroplaneFactor <= 1.0;
        Snap.bHydroplaneValid = bHydroOk;
        Snap.HydroplaneFactor = bHydroOk ? W.HydroplaneFactor : 0.0;
        Snap.bWearActive = false;
        Snap.bDamaged = TireState.DamageState.IsEnabled()
            && (TireState.DamageState.CornerSusp[I] >= TourDamage::Constants::HudCornerWarnThreshold);
        Snap.bValid = Snap.bThermalValid && FMath::IsFinite(Snap.PressureKPa) && Snap.PressureKPa > 0.;
    }
    {
        const TourDamage::FState& Dmg = TireState.DamageState;
        FTourDamageTelemetry& OutDmg = Instruments.Damage;
        OutDmg.Mode = Dmg.Mode;
        OutDmg.FrontAero = float(Dmg.FrontAero);
        OutDmg.RearAero = float(Dmg.RearAero);
        for (int32 I = 0; I < 4; ++I)
        {
            OutDmg.CornerSusp[I] = float(Dmg.CornerSusp[I]);
        }
        OutDmg.SteerBiasDeg = float(Dmg.SteerBiasDeg());
        OutDmg.bAnyDamaged = Dmg.HasHudWarning();
        OutDmg.bRecovering = (Dmg.bRecovering != 0);
    }
    TourMfd::BuildTelemetry(MfdState, TireState, Instruments.Mfd);

    if (SafeDt > 0. && SafeDt <= 0.25)
    {
        Instruments.HudClockS += SafeDt;
        Instruments.SampleStaleS = 0.;
        Instruments.bHasValidSample = true;
    }
    else if (SafeDt > 0.25)
    {
        Instruments.SampleStaleS += SafeDt;
    }
}

bool ATourDriver::HandleDriveSessionInput(APlayerController* PC, float Dt, bool Live, bool& bOutMenuBlocking)
{
    TourInput::SamplePlayerController(PC);
    if (!bInputReady && !GIsEditor && (Live || bAutoDrive))
    {
        if (bAutoDrive)
        {
            PC->bShowMouseCursor = true;
            PC->bEnableClickEvents = true;
            // Keep the clickable exit button, but use relative motion during a drag.
            PC->SetInputMode(FInputModeGameAndUI().SetLockMouseToViewportBehavior(EMouseLockMode::LockOnCapture)
                .SetHideCursorDuringCapture(true));
        }
        else
        {
            // Deliver the first press even when it also reacquires viewport focus.
            PC->SetInputMode(FInputModeGameOnly().SetConsumeCaptureMouseDown(false));
        }
        bInputReady = true;
    }
    if (bPendingWindowApply)
    {
        ApplyWindowResCommand();
        bPendingWindowApply = false;
    }
    bPauseTransitionFrame = false;

    // 0) Post-Race Results Leaderboard overlay (LIVE unpaused track continues behind modal!).
    //    CRITICAL: return true with bOutMenuBlocking = true so StepPrimaryVehicleDrive and
    //    ContactSim->Begin(...) keep ticking Chaos suspension safely while the world is unpaused.
    if (IsRaceResultsOpen())
    {
        HandleRaceResultsInput(PC, Dt);
        bOutMenuBlocking = true;
        if (PerfOverlay) PerfOverlay->RecordFrameFromEngine(Dt);
        return true;
    }

    // 0b) Live Auto-Cooldown Choreography (GloryCrossing / CooldownSweep):
    //     block Pause / Settings / Menu / Recovery, and listen for Enter / Space / Gamepad A fast-forward skip at t >= 0.80 s.
    if (FinishPresentation.Phase == TourRace::EFinishPresentationPhase::GloryCrossing
        || FinishPresentation.Phase == TourRace::EFinishPresentationPhase::CooldownSweep)
    {
        if (FinishPresentation.CanSkip()
            && (PC->WasInputKeyJustPressed(EKeys::Enter)
                || PC->WasInputKeyJustPressed(EKeys::SpaceBar)
                || PC->WasInputKeyJustPressed(EKeys::Gamepad_FaceButton_Bottom)))
        {
            bPendingFinishSkip = true;
        }
        bOutMenuBlocking = false;
        if (PerfOverlay) PerfOverlay->RecordFrameFromEngine(Dt);
        return true;
    }

    // 0c) Option C Manual Cooldown Lap & Spectate Leader-Finished wait:
    //     listen for Enter / Space / Gamepad A (after 0.80 s) to open live-track Results while keeping normal controls active!
    if ((FinishPresentation.Phase == TourRace::EFinishPresentationPhase::ManualCooldown && FinishPresentation.CanSkip())
        || (FinishPresentation.bLeaderFinishedBannerActive && FinishPresentation.LeaderWaitElapsedS >= TourRace::FinishConstants::SkipUnlockS))
    {
        if (!SettingsMenu.bOpen && !PauseMenu.bOpen
            && (PC->WasInputKeyJustPressed(EKeys::Enter)
                || PC->WasInputKeyJustPressed(EKeys::SpaceBar)
                || PC->WasInputKeyJustPressed(EKeys::Gamepad_FaceButton_Bottom)))
        {
            bPendingFinishSkip = true;
        }
    }

    // 1) In-Game Pause Menu active (world paused; handles Pause Menu & Settings-from-Pause).
    if (PauseMenu.bOpen)
    {
        if (SettingsMenu.bOpen)
        {
            if (PC->WasInputKeyJustPressed(EKeys::F1) || PC->WasInputKeyJustPressed(EKeys::Gamepad_Special_Right))
                CloseSettings();
            else
                HandleSettingsInput(PC, Dt);
            bOutMenuBlocking = true;
            return false;
        }
        HandlePauseMenuInput(PC);
        // Stay paused (or skip physics on the exact resume frame because UWorld::Tick
        // already latched bIsPaused=true for this frame; Chaos resumes cleanly next frame).
        bOutMenuBlocking = true;
        return false;
    }

    // 2) Direct-to-Settings via F1 (preserves existing F1 muscle memory & Settings UI flow).
    const bool bSettingsWasOpen = SettingsMenu.bOpen;
    const bool bToggleDirectSettings = bSettingsWasOpen
        ? (PC->WasInputKeyJustPressed(EKeys::F1) || PC->WasInputKeyJustPressed(EKeys::Gamepad_Special_Right))
        : (bEnableSettingsKey && PC->WasInputKeyJustPressed(EKeys::F1));
    if (bToggleDirectSettings)
    {
        if (SettingsMenu.bOpen) CloseSettings();
        else OpenSettings();
    }
    if (SettingsMenu.bOpen && !bToggleDirectSettings) HandleSettingsInput(PC, Dt);
    const bool bMenuBlocking = SettingsMenu.bOpen || bSettingsWasOpen || bToggleDirectSettings;
    bOutMenuBlocking = bMenuBlocking;

    // 3) In-Game ESC / Gamepad Start opens Pause Menu during active Drive / Race / Spectate.
    const bool bCanOpenPause = !bMenuBlocking && !bTest && !bProbe && !bLapTest && !bPhoto && !bStraightTest
        && AutoLapGoal == 0 && (Live || IsInteractiveAutoDrive());
    if (bCanOpenPause && (PC->WasInputKeyJustPressed(EKeys::Escape) || PC->WasInputKeyJustPressed(EKeys::Gamepad_Special_Right)))
    {
        OpenPauseMenu();
        // UWorld::Tick latched bIsPaused=false at the start of this frame, so Chaos will run
        // one final step before pausing on the next frame; let StepPrimaryVehicleDrive keep
        // ContactSim supported with neutral controls for this single transition frame.
        bPauseTransitionFrame = true;
        bOutMenuBlocking = true;
        return true;
    }

    // M returns to the main menu from manual or interactive AI driving.
    if (!bMenuBlocking && !bTest && !bProbe && !bLapTest && !bPhoto && !bStraightTest && !bStraight
        && (Live || IsInteractiveAutoDrive()) && PC->WasInputKeyJustPressed(EKeys::M))
    {
        EnterMenu();
        return false;
    }
    if (bAutoDrive && AutoLapGoal > 0 && !bMenuBlocking && PC->WasInputKeyJustPressed(EKeys::Escape))
    {
        ExitAutoDrive(TEXT("Esc"));
        return false;
    }
    const auto Press = [PC, Live](FKey Key) { return Live && PC->WasInputKeyJustPressed(Key); };
    // Full race/grid restart now lives safely inside the ESC Pause Menu (Item 209).
    // In-game R / Y / Gamepad Y ONLY recovers the player car onto the track when
    // genuinely off-track, overturned, or stuck (silently ignored on asphalt & kerbs,
    // during standing-start lights hold, and in Spectate mode).
    const bool bAllowTrackRecover = Live && !bMenuBlocking && !bStraight
        && !IsSpectatorSession() && !IsStartHoldActive() && Route.Length > 0.;
    const bool bRecoverPressed = bAllowTrackRecover && (
        PC->WasInputKeyJustPressed(EKeys::R)
        || PC->WasInputKeyJustPressed(EKeys::Y)
        || PC->WasInputKeyJustPressed(EKeys::Gamepad_FaceButton_Top));
    if (bRecoverPressed)
    {
        RecoverPlayerToTrack();
    }
    const double FallOutFloorCm = bStraight ? -300. : Route.FallOutFloorZCm();
    if (!bMenuBlocking && !bAutoDrive && GetActorLocation().Z < FallOutFloorCm)
        ReturnToGrid();
    if (!bMenuBlocking && (Press(EKeys::I) || Press(EKeys::Gamepad_FaceButton_Right)))
    {
        bInspect = !bInspect;
        Azimuth = 0;
        Elevation = 14;
        Distance = 660;
        Camera->SetFieldOfView(80.f);
    }
    if (FTourChaseCamera::ShouldCycleViewOnInput(bMenuBlocking, bInspect, Live || bAutoDrive,
            PC->WasInputKeyJustPressed(EKeys::V),
            PC->WasInputKeyJustPressed(EKeys::Gamepad_Special_Left)))
    {
        if (IsSpectatorSession())
        {
            CycleSpectateCameraView();
        }
        else
        {
            Chase.CycleView();
        }
    }
    if (!bMenuBlocking && !bInspect && IsTvBroadcastCameraActive()
        && (PC->WasInputKeyJustPressed(EKeys::C) || PC->WasInputKeyJustPressed(EKeys::Gamepad_RightThumbstick)))
    {
        ForceNextTvCameraRig();
    }
    if (FTourTvDirector::ShouldToggleAutoBattleOnInput(
            bMenuBlocking, bInspect, IsTvBroadcastCameraActive(),
            PC->WasInputKeyJustPressed(EKeys::B),
            PC->WasInputKeyJustPressed(EKeys::Gamepad_FaceButton_Left)))
    {
        ToggleTvAutoBattle();
    }
    if (!bMenuBlocking && IsSpectatorSession() && RaceCars.Num() > 1)
    {
        if (PC->WasInputKeyJustPressed(EKeys::Tab) || PC->WasInputKeyJustPressed(EKeys::RightBracket)
            || PC->WasInputKeyJustPressed(EKeys::Gamepad_RightShoulder))
            CycleFocusCar(1);
        else if (PC->WasInputKeyJustPressed(EKeys::LeftBracket)
            || PC->WasInputKeyJustPressed(EKeys::Gamepad_LeftShoulder))
            CycleFocusCar(-1);
        else
        {
            static const FKey NumKeys[] = {EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four,
                EKeys::Five, EKeys::Six, EKeys::Seven, EKeys::Eight, EKeys::Nine};
            for (int32 K = 0; K < UE_ARRAY_COUNT(NumKeys) && K < RaceCars.Num(); ++K)
                if (PC->WasInputKeyJustPressed(NumKeys[K])) { SetFocusCar(K); break; }
        }
    }
    if (!bMenuBlocking && !IsSpectatorSession() && Press(EKeys::B))
    {
        bShowCue = !bShowCue;
        if (!bShowCue && !bBrakeAssistAid) Cue = {};
    }
    if (!GIsEditor && !bMenuBlocking && !bMenu && PC->WasInputKeyJustPressed(EKeys::F3))
    {
        Settings.PerfOverlay = TourHudLayout::NextPerfOverlayMode(Settings.PerfOverlay);
        if (PerfOverlay) PerfOverlay->SetEnabled(Settings.PerfOverlay != TourSettings::EPerfOverlayMode::Off);
    }
    if (!GIsEditor && !bMenuBlocking && !bMenu)
    {
        const bool bShiftDown = PC->IsInputKeyDown(EKeys::LeftShift) || PC->IsInputKeyDown(EKeys::RightShift);
        if (PC->WasInputKeyJustPressed(EKeys::F6))
        {
            if (bShiftDown && PhysicsDebugState.bOpen) TogglePhysicsDebugCompact();
            else TogglePhysicsDebug();
        }
        else if (PhysicsDebugState.bOpen && PC->WasInputKeyJustPressed(EKeys::F7))
        {
            TogglePhysicsDebugCompact();
        }
    }
    if (PerfOverlay) PerfOverlay->RecordFrameFromEngine(Dt);
    return true;
}

void ATourDriver::TogglePhysicsDebug()
{
    if (TourPhysicsDebug::ToggleOpen(PhysicsDebugState))
    {
        TourPhysicsDebug::UpdateOverlayState(PhysicsDebugState, 0.0, *this, /*bForceRefresh=*/true);
    }
}

void ATourDriver::TogglePhysicsDebugCompact()
{
    TourPhysicsDebug::ToggleCompact(PhysicsDebugState);
}

void ATourDriver::HandleMfdDriveInput(APlayerController* PC, float Dt, bool Live, bool bMenuBlocking)
{
    TourMfd::TickTimer(MfdState, double(Dt));
    const bool bAllowMfdInput = PC != nullptr
        && Live
        && !bMenuBlocking
        && !bMenu
        && !bParticipantCar
        && !bAutoDrive
        && !IsSpectatorSession()
        && !bInspect
        && !bStraight
        && bUltra
        && !bPhysicsCompat
        && !IsFinishSequenceActive();
    if (!bAllowMfdInput)
    {
        MfdState.LastHeldAdjustDir = 0;
        MfdState.RepeatCooldownS = 0.0;
        return;
    }

    auto JustPressed = [PC](const FKey& Key) { return PC->WasInputKeyJustPressed(Key); };
    auto IsDown = [PC](const FKey& Key) { return PC->IsInputKeyDown(Key); };

    if (JustPressed(EKeys::Gamepad_DPad_Up) || JustPressed(EKeys::Up))
    {
        TourMfd::StepRow(MfdState, -1);
    }
    else if (JustPressed(EKeys::Gamepad_DPad_Down) || JustPressed(EKeys::Down))
    {
        TourMfd::StepRow(MfdState, 1);
    }

    const bool bDecPressed = JustPressed(EKeys::Gamepad_DPad_Left) || JustPressed(EKeys::Left) || JustPressed(EKeys::LeftBracket);
    const bool bIncPressed = JustPressed(EKeys::Gamepad_DPad_Right) || JustPressed(EKeys::Right) || JustPressed(EKeys::RightBracket);
    const bool bDecDown = IsDown(EKeys::Gamepad_DPad_Left) || IsDown(EKeys::Left) || IsDown(EKeys::LeftBracket);
    const bool bIncDown = IsDown(EKeys::Gamepad_DPad_Right) || IsDown(EKeys::Right) || IsDown(EKeys::RightBracket);

    if (bIncPressed && !bDecPressed)
    {
        TourMfd::AdjustSelected(MfdState, 1);
        MfdState.LastHeldAdjustDir = 1;
        MfdState.RepeatCooldownS = TourMfd::RepeatInitialDelayS;
    }
    else if (bDecPressed && !bIncPressed)
    {
        TourMfd::AdjustSelected(MfdState, -1);
        MfdState.LastHeldAdjustDir = -1;
        MfdState.RepeatCooldownS = TourMfd::RepeatInitialDelayS;
    }
    else if (MfdState.LastHeldAdjustDir != 0)
    {
        const bool bStillHeld = (MfdState.LastHeldAdjustDir > 0) ? (bIncDown && !bDecDown) : (bDecDown && !bIncDown);
        if (!bStillHeld)
        {
            MfdState.LastHeldAdjustDir = 0;
            MfdState.RepeatCooldownS = 0.0;
        }
        else if (MfdState.RepeatCooldownS <= 0.0)
        {
            TourMfd::AdjustSelected(MfdState, MfdState.LastHeldAdjustDir);
            MfdState.RepeatCooldownS = TourMfd::RepeatIntervalS;
        }
    }
}

void ATourDriver::StepPrimaryVehicleDrive(APlayerController* PC, float Dt, bool Live, bool bMenuBlocking,
    bool bReference, bool bKerbGrassPhotos, bool bCircuitPhotos)
{
    HandleMfdDriveInput(PC, Dt, Live, bMenuBlocking);
    const auto Down = [PC, Live](FKey Key) { return Live && PC->IsInputKeyDown(Key) ? 1.f : 0.f; };
    const auto Axis = [PC, Live](FKey Key) { return Live ? PC->GetInputAnalogKeyState(Key) : 0.f; };
    const auto Press = [PC, Live](FKey Key) { return Live && PC->WasInputKeyJustPressed(Key); };

    const FTransform T = GetActorTransform();
    const FVector Position = T.GetLocation(), Forward = GetActorForwardVector();
    const FVector Velocity = Chassis->GetPhysicsLinearVelocity() * .01;
    const TourDrive::FProjection Road = bStraight ?
        TourDrive::FProjection{Position.X, FMath::Abs(Position.Y - TourModeInternal::GridOrigin.Y), {1., 0.}, {Position.X, TourModeInternal::GridOrigin.Y}, 0} :
        Route.Project3D(Position, LastRoadEdge);
    if (!bStraight) LastRoadEdge = Road.Edge;
    bWrongWay = (FVector2D(Velocity) | Road.Tangent) < -3.;
    Speed = Velocity.Size2D() * 3.6;
    // Physics-derived speed-dependent road-wheel steering envelope (degrees):
    // Ackermann kinematics + slick peak slip angle reserve so low speed keeps
    // full lock (~26 deg GT3 / ~31 deg SU7) and high speed retains cornering
    // authority (~8.9 deg @ 250 km/h instead of collapsed 0.97 deg).
    // Legacy compat and open-loop Probe keep historical 33/(1+0.00053*kph^2).
    const auto& CarSpec = Vehicle();
    const double MaxLockDeg = CarSpec.SteerMaxLockDeg;
    const double PeakAlphaDeg = FMath::RadiansToDegrees(TireState.Params.PeakSlipAngle);
    const double EstMaxLatMps2 = CarSpec.EstMaxLatG * 9.81;
    const double SteerYawRateRadS = Chassis->GetPhysicsAngularVelocityInRadians().Z;
    const double SteerSideslipRad = FMath::Atan2(Velocity | GetActorRightVector(),
        FMath::Max(1., FMath::Abs(Velocity | Forward.GetSafeNormal2D())));
    float Limit = 33.f;
    if (bGT3 && bUltra && !bPhysicsCompat && !bProbe)
    {
        // Physics 2.1 Pillar 2 + Post-2.1 Bugfix: Wire live front MF6.2 EffectiveAlphaPeakDeg,
        // HydroplaneFactor, live effective MuY, and circuit-trimmed / dirty-air / damage ClA
        // via shared BuildGt3LiveSteerEnvelopeInput (0-ULP parity with ParallelFor AI Car 0).
        const double FrontWet = 0.5 * (
            (TireState.BrakeSurfaceState.LastUsedWet[0].bValid ? TireState.BrakeSurfaceState.LastUsedWet[0].SurfaceWetness : 0.0) +
            (TireState.BrakeSurfaceState.LastUsedWet[1].bValid ? TireState.BrakeSurfaceState.LastUsedWet[1].SurfaceWetness : 0.0));
        const double LiveFrontAlphaDeg = 0.5 * (Powertrain.Wheel[0].EffectiveAlphaPeakDeg + Powertrain.Wheel[1].EffectiveAlphaPeakDeg);
        const double LiveFrontMuY = (Powertrain.Wheel[0].MuY > 0.0 && Powertrain.Wheel[1].MuY > 0.0)
            ? (0.5 * (Powertrain.Wheel[0].MuY + Powertrain.Wheel[1].MuY))
            : FMath::Max(Powertrain.Wheel[0].MuY, Powertrain.Wheel[1].MuY);
        const double LiveFrontHydro = FMath::Max(Powertrain.Wheel[0].HydroplaneFactor, Powertrain.Wheel[1].HydroplaneFactor);
        const double TrimClAScale = TourAero::GetGt3AeroTrim(TireState.AeroTrimPackage).ClAScale;
        const double DmgDfScale = TireState.DamageState.IsActive()
            ? (0.5 * (TireState.DamageState.FrontDownforceScale() + TireState.DamageState.RearDownforceScale()))
            : 1.0;
        const double EffMassKg = TireState.FuelStint.bEnabled
            ? TireState.FuelStint.EffectiveMassKg
            : TireState.Profile.MassKg;
        const TourSteering::FLiveSteerEnvelopeInput EnvIn = TourSteering::BuildGt3LiveSteerEnvelopeInput(
            Velocity.Size2D(), TireState.Profile.WheelbaseM, MaxLockDeg, PeakAlphaDeg,
            LiveFrontAlphaDeg, LiveFrontMuY, LiveFrontHydro, double(GripScale), FrontWet,
            EffMassKg, TireState.AeroAirDensityKgM3, CarSpec.BaseClA, TrimClAScale,
            TireState.AeroDraft, TourAero::Gt3DraftingFrontDownforceLoss, DmgDfScale,
            double(SteeringInput), SteerYawRateRadS, SteerSideslipRad);
        Limit = float(TourSteering::LiveGripSteerEnvelopeDeg(EnvIn));
    }
    else
    {
        Limit = (bUltra && !bPhysicsCompat && !bProbe)
            ? float(TourSteering::PhysicalSteerLimitDeg(Velocity.Size2D(),
                3.0, MaxLockDeg, PeakAlphaDeg, EstMaxLatMps2))
            : FMath::Clamp(33.0 / (1.f + .00053f * Speed * Speed), bUltra ? .35 : 3., 33.0);
    }
    // Read the unprocessed steering axis so the local dead zone is applied once.
    const bool ManualUltra = Live && bUltra && !bStraight
#if WITH_DEV_AUTOMATION_TESTS
        && !GroundCheck
#endif
        ;
    const float Wheel = ManualUltra && PC->PlayerInput ? PC->PlayerInput->GetRawKeyValue(EKeys::Gamepad_LeftX)
        : Axis(EKeys::Gamepad_LeftX);
    TourSteering::FInputFilter SteeringFilter;
    SteeringFilter.Deadzone = Settings.SteeringDeadzone;
    SteeringFilter.CurveExponent = Settings.SteeringCurve;
    SteeringFilter.LinearScale = Settings.SteeringSensitivity;
    SteeringFilter.QuadraticMix = .48;
    TourDrive::FManualInput Controls;
    if (!bMenuBlocking)
    {
        const float RawPadBrake = Axis(EKeys::Gamepad_LeftTriggerAxis);
        const float ShapedPadBrake = (RawPadBrake > 0.f)
            ? float(TourSteering::ApplyPedalCurve(double(RawPadBrake), Settings.BrakeGamma, 0.0))
            : 0.f;
        Controls = {Down(EKeys::D) - Down(EKeys::A), Wheel,
            FMath::Max(Down(EKeys::W), Axis(EKeys::Gamepad_RightTriggerAxis)),
            FMath::Max(Down(EKeys::S), ShapedPadBrake)};
    }
    if (bBrakeAssistAid && !bMenuBlocking && Live && bUltra && !bStraight)
    {
        // P5 Proportional Corner Brake Assist: smoothly modulates brake pedal [0..1]
        // via TourBrakeModes::AutoBrakePedal() proportional speed-error / distance solver
        // while keeping full manual driver brake override via Max(DriverBrake, AssistBrake).
        AutoBrakeAssistState.bEnabled = true;
        const double V = Velocity.Size2D();
        const double TargetMps = Cue.TargetKph / 3.6;
        AutoBrakeAidPedal = TourBrakeModes::CornerBrakeAssistPedal(
            AutoBrakeAssistState, LastCueBrakeEnv,
            Cue.bBrake, V, TargetMps, Cue.DistanceToCornerM, Cue.MarginM, double(Dt));
        Controls.Brake = FMath::Max(Controls.Brake, float(AutoBrakeAidPedal));
    }
    else
    {
        AutoBrakeAssistState = {};
        AutoBrakeAidPedal = 0.;
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (ManualReplay)
    {
        const int32 Test = ManualReplay->Test;
        Controls = {};
        ManualReplay->Read(*this, Road, Time, Limit, Controls);
        if (Test != ManualReplay->Test) return;
    }
    else if (Live && !bMenuBlocking && !bStraight && FParse::Param(FCommandLine::Get(), TEXT("TourHudBrakeProbe")))
    {
        // Automation-only manual straight-approach probe for live GPU HUD braking-cue / ABS captures.
        const bool bApplyBrake = FParse::Param(FCommandLine::Get(), TEXT("TourHudBrakeAbs"));
        Controls = {};
        if (Cue.bBrake && bApplyBrake)
        {
            Controls.Throttle = 0.f;
            Controls.Brake = 1.f;
        }
        else if (!Cue.bBrake)
        {
            Controls.Throttle = 1.f;
            Controls.Brake = 0.f;
        }
    }
    else if (Live && !bMenuBlocking && !bStraight && FParse::Param(FCommandLine::Get(), TEXT("TourHudTcProbe")))
    {
        // Automation-only low-gear corner-exit WOT probe for live GPU HUD TCS cut bar captures.
        Controls = {};
        Controls.Throttle = 1.f;
        Controls.Brake = 0.f;
        Controls.Keys = (Time >= 1.2) ? 1.f : 0.f;
    }
#endif
    float Pedal = bTest ? (Time < 2.5f ? .60f : 0.f) : Controls.Throttle;
    float Brake = bTest ? (Time > 2.5f ? 1.f : 0.f) : Controls.Brake;
    float Input = bTest ? .055f : Controls.Demand(SteeringFilter);
    bool bWheelInputActive = false;
    float WheelDirectSteerDeg = 0.f;
    int32 WheelShiftReq = 0;
    if (WheelDevice && WheelDevice->IsConnected() && Live && !bMenuBlocking)
    {
        const FTourWheelSample WS = WheelDevice->PollInput();
        if (WS.bConnected)
        {
            bWheelInputActive = true;
            Pedal = FMath::Max(Pedal, float(WS.Throttle));
            const float ShapedWheelBrake = (WS.Brake > 0.0)
                ? float(TourSteering::ApplyPedalCurve(WS.Brake, Settings.BrakeGamma, 0.0))
                : 0.f;
            Brake = FMath::Max(Brake, ShapedWheelBrake);
            const double SpecSteerRatio = Vehicle().SteeringRatio;
            const double SteerRatio = (FMath::IsFinite(SpecSteerRatio) && SpecSteerRatio > 1.0)
                ? SpecSteerRatio
                : TourSteering::DefaultSteeringRatio;
            const double RoadRad = RoadWheelAngleRadFromNorm(WS.SteeringNorm,
                double(Settings.WheelRotationDeg), SteerRatio, FMath::DegreesToRadians(MaxLockDeg));
            WheelDirectSteerDeg = float(FMath::RadiansToDegrees(RoadRad));
            Input = float(FMath::Clamp(WS.SteeringNorm, -1., 1.));
            if (WS.bShiftUpPressed && !bPrevWheelShiftUp) WheelShiftReq = 1;
            else if (WS.bShiftDownPressed && !bPrevWheelShiftDown) WheelShiftReq = -1;
            bPrevWheelShiftUp = WS.bShiftUpPressed;
            bPrevWheelShiftDown = WS.bShiftDownPressed;
        }
    }
    else
    {
        bPrevWheelShiftUp = false;
        bPrevWheelShiftDown = false;
    }
    ManualLimit = Limit;
    if (bStraightTest)
    {
        // Open-loop normalized controls only. Settle, launch, coast, full brake.
        const double Seconds = Time - Dt + 1.e-6;
        Pedal = Seconds >= 2. && Seconds < 62. ? 1.f : 0.f;
        Brake = Seconds >= 72. ? 1.f : 0.f;
        Input = 0.f;
    }
    if (bProbe || bLapTest)
    {
        MinDt = FMath::Min(MinDt, double(Dt));
        MaxDt = FMath::Max(MaxDt, double(Dt));
        ++Ticks;
    }
    if (bProbe)
    {
        // Open-loop lane change on the grid straight. Commands are applied at
        // the start of each time interval, before this tick's physics step.
        const double Seconds = Time - Dt + 1.e-6;
        Pedal = Seconds < 4. ? 1.f : 0.f;
        Input = Seconds < 4. ? 0.f : Seconds < 4.5 ? .28f : Seconds < 5. ? -.28f : 0.f;
        Brake = Seconds < 6. ? 0.f : .90f;
        const double ProbeAlong = (bStraight || ActiveTrackId() == TourTrackRegistry::ETourCircuitId::SilverstoneGP)
            ? Position.X : Road.Along;
        if (Brake > 0 && BrakeStation < 0) BrakeStation = ProbeAlong;
        PeakSpeed = FMath::Max(PeakSpeed, Speed);
        PeakYaw = FMath::Max(PeakYaw, FMath::Abs(Chassis->GetPhysicsAngularVelocityInDegrees().Z));
    }
    const bool bFinishAutoCooldown = FinishPresentation.IsAutoCooldownActive() && !bAutoDrive && !bStraight && Route.Length > 0.;
    const bool bSpectateCar0Cooldown = bAutoDrive && !bParticipantCar && !bStraight && Route.Length > 0.
        && bCarFinishedRace && (ShouldRunInteractiveFinishSequence() || IsFinishSequenceActive());
    if (bMenuBlocking && Live && !bFinishAutoCooldown && !bSpectateCar0Cooldown)
    {
        // On the single transition frame entering Pause Menu, coast neutrally instead of
        // slamming brakes; while direct F1 Settings is open, hold the car stationary.
        Pedal = 0.f;
        Brake = bPauseTransitionFrame ? 0.f : 1.f;
        Input = 0.f;
    }
    const TourStart::FTourStartSequenceState& StartState = GetStartSequence();
    const TourDrive::EAIDifficulty ActiveDiff = Racer ? Racer->Difficulty : TourModeInternal::ToDriverDifficulty(Settings.AiDifficulty);
    const bool bStartHold = TourRace::IsCarStaggeredLaunchHoldActive(
        StartState.IsHoldActive(),
        StartState.bEnabled,
        StartState.RaceElapsedS,
        ActiveGridSlot.ReleaseDelayS,
        0.0,
        bAutoDrive,
        RaceCars.Num() > 1,
        ActiveDiff,
        DriverIdentity.CarIndex,
        DriverIdentity.DriverDNA);
    const auto& Layout = Body->Layout();
    // Wave 2B: Snapshot lock-free 2048x64 track wetness & dynamic dry-line field ONCE per tick (0 heap alloc).
    const TSharedPtr<const TourWetness::FTourWetnessSnapshot> ActiveWetSnap =
        IsValid(Circuit) ? Circuit->GetWetnessSnapshot() : nullptr;
    const bool bLiveWetSnap = ActiveWetSnap.IsValid() && ActiveWetSnap->IsWetActive();
    TourWetness::FTrackWetnessFieldView LiveWetView;
    if (bLiveWetSnap)
    {
        LiveWetView.Snapshot = ActiveWetSnap.Get();
        LiveWetView.DefaultHalfWidthM = Route.HalfWidth * 0.01;
        LiveWetView.GlobalRainIntensity = FMath::Clamp(double(ActiveWetSnap->Env.RainRateMmPerHr) / 14.0, 0.0, 1.0);
        LiveWetView.MeanTrackWetness = (Circuit->GetWetnessSim() != nullptr)
            ? FMath::Clamp(double(Circuit->GetWetnessSim()->GetMeanSurfaceWetness()), 0.0, 1.0)
            : FMath::Clamp(double(Instruments.Weather.TrackWetness), 0.0, 1.0);
        if (const UWorld* WxWorld = GetWorld())
        {
            if (const UTourWeatherSubsystem* WxSub = WxWorld->GetSubsystem<UTourWeatherSubsystem>())
            {
                LiveWetView.GlobalRainIntensity = FMath::Clamp(double(WxSub->GetVisualState().RainIntensity), 0.0, 1.0);
            }
        }
        LiveWetView.bWetActive = true;
    }

    int32 PrimaryAiRecoveryShift = 0;
    TourAI::FAIRecoveryOutput PrimaryAiRecOut;
    // Aim from the rear axle at a point ahead on the road. Both drivers
    // feed normalized controls through the same filter and tires as a gamepad.
    if (Racer && bStartHold)
    {
        Racer->SetWetnessField(LiveWetView);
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
    else if (Racer)
    {
        Racer->SetWetnessField(LiveWetView);
        if (bUltra && !bGT3)
        {
            Racer->Car.AvailableDCWatts = Battery.AvailableW(Dt);
            Racer->SetPowerBudget(Battery.AvailableW(1.0));
        }
        const bool bShiftActive = bGT3 && (TireState.ShiftBlipTimer > 0. || TireState.ShiftEngageTimer > 0.);
        double CarGravelFrac = 0.;
        if (ContactSim)
        {
            for (int32 I = 0; I < 4; ++I)
                CarGravelFrac = FMath::Max(CarGravelFrac, ContactSim->PatchInfo[I].GravelFraction);
        }
        if (bAutoDrive && !bStraight && IsRaceCountingMode())
        {
            PrimaryAiRecOut = StepAiTrackRecovery(Dt, Position, Forward, Velocity, Road, CarGravelFrac);
            if (PrimaryAiRecOut.bRequestSafeTeleport)
            {
                RecoverAiCarToTrack();
                return;
            }
        }
        // Wave 2B: Solo Wet AI runs emergent wet-line & Dynamic Dry-Line Lattice selection when bLiveWetSnap;
        // Solo Dry (!bLiveWetSnap) skips EvaluateRacecraft completely for bit-identical +0.000 s dry baseline!
        if (bLiveWetSnap && bAutoDrive && !bStraight && RaceCars.Num() <= 1 && Route.Length > 100.0)
        {
            const double TrackLengthM = Route.Length * 0.01;
            const double PlanLatM = Racer->SamplePlannedLateralOffsetM(Road.Edge);
            const double HalfWM = Racer->SampleHalfWidthM(Road.Edge);
            double UpcomingK = 0.0;
            for (double DistM : {0., 25., 55., 85.})
            {
                const double K = Racer->SampleSignedCurvatureAhead(Road.Edge, DistM);
                if (FMath::Abs(K) > FMath::Abs(UpcomingK)) UpcomingK = K;
            }
            const FVector2D RoadRight(-Road.Tangent.Y, Road.Tangent.X);
            TourRace::FCarTrackState SoloState;
            SoloState.CarIndex = DriverIdentity.CarIndex;
            SoloState.StationM = Road.Along * 0.01;
            SoloState.LateralM = ((FVector2D(Position) - Road.Point) | RoadRight) * 0.01;
            SoloState.SpeedMps = Velocity.Size2D();
            SoloState.HalfWidthM = Racer->Car.HalfWidth;
            SoloState.HalfLengthM = 0.5 * (Racer->Car.FrontOverhangM + Racer->Car.RearOverhangM);
            SoloState.FrontOverhangM = Racer->Car.FrontOverhangM;
            SoloState.RearOverhangM = Racer->Car.RearOverhangM;
            SoloState.LapCount = Lap.Count;
            SoloState.LapProgressM = Lap.Progress * 0.01;
            SoloState.TotalProgressM = Lap.Count * TrackLengthM + SoloState.LapProgressM;
            SoloState.RaceElapsedS = Time;
            SoloState.bHighDifficulty = (Racer->Difficulty == TourDrive::EAIDifficulty::High);
            SoloState.DifficultyTier = uint8(Racer->Difficulty);
            TArray<TourRace::FCarTrackState> SoloCars;
            SoloCars.Add(SoloState);
            const TourAI::FTrackPreviewView SoloPreview = Racer->BuildTrackPreviewView(
                TrackLengthM, HalfWM, PlanLatM, UpcomingK, SoloState.SpeedMps);
            const TourRace::FRacecraftDecision SoloDecision = TourRace::EvaluateRacecraft(
                SoloState, SoloCars, TrackLengthM, HalfWM, PlanLatM, UpcomingK,
                Racer->PersonalityProfile, Dt, RacecraftMemory, &SoloPreview, &Racer->DriverDNA);
            Racer->SetRacecraftInput(SoloDecision.DriverInput);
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
        if (PrimaryAiRecOut.bOverrideControls)
        {
            Input = PrimaryAiRecOut.SteerNorm;
            Pedal = PrimaryAiRecOut.Throttle;
            Brake = PrimaryAiRecOut.Brake;
            PrimaryAiRecoveryShift = PrimaryAiRecOut.ShiftRequest;
            TargetSpeed = PrimaryAiRecOut.RejoinSpeedCapMps * 3.6;
        }
    }
    else if (bLapTest || bAutoDrive)
    {
        const double LookAhead = bAutoDrive ? FMath::Clamp(Speed * 15., 1050., 2350.) : 1150.;
        const FVector2D Rear = FVector2D(Position - Forward * Layout.Rear);
        const FVector2D Delta = Route.At(Road.Along + LookAhead) - Rear;
        const double Lateral = Delta | FVector2D(GetActorRightVector());
        const double Requested = FMath::RadiansToDegrees(FMath::Atan2(2. * Layout.Base() * Lateral, Delta.SizeSquared()));
        Input = FMath::Clamp(Requested / Limit, -1., 1.);
        if (bAutoDrive)
        {
            TargetSpeed = TourModeDriveInternal::SampleUnifiedSafePlanKph(
                SharedHighBrakePlan, Route, Road.Along, Velocity.Size2D(), double(SpeedCap));
            const double Error = TargetSpeed - Speed;
            Pedal = FMath::Clamp(.10 + Error * .08, 0., 1.);
            Brake = FMath::Clamp((-Error - 1.5) * .08, 0., .70);
        }
        else
        {
            TargetSpeed = TourModeDriveInternal::SampleUnifiedSafePlanKph(
                SharedHighBrakePlan, Route, Road.Along, Velocity.Size2D(), 95.);
            Pedal = FMath::Clamp(.08 + (TargetSpeed - Speed) * .06, 0., .72);
            Brake = FMath::Clamp((Speed - TargetSpeed - 1.) * .05, 0., .5);
        }
    }
    const bool bCooldownCruise = bFinishAutoCooldown || bSpectateCar0Cooldown;
    if (bCooldownCruise)
    {
        // AI 4.3 Wave 2 (P1-04): Unified SharedHighBrakePlan-grounded CooldownCruise controller
        // shared identically by Player auto-cruise, Spectate Car 0, and AI Participants 1..7!
        // Emergency corner safety brake cap lifted 0.18f -> 0.55f for safe 270+ kph T1 crossings
        // while keeping normal straight cooldown deceleration gentle (<= 0.25 g).
        float Blend = 0.0f;
        if (bSpectateCar0Cooldown)
        {
            PostFinishElapsedS += double(Dt);
            Blend = (PostFinishElapsedS >= TourRace::FinishConstants::AiPostFinishDelayS)
                ? float(FMath::SmoothStep(
                    TourRace::FinishConstants::AiPostFinishDelayS,
                    TourRace::FinishConstants::AiPostFinishDelayS + 1.0,
                    PostFinishElapsedS))
                : 0.0f;
        }
        else
        {
            Blend = FMath::Clamp(FinishPresentation.ControlBlendToAi, 0.f, 1.f);
        }

        const double HalfWCm = Route.HalfWidthAtEdge(Road.Edge);
        const double EgoLatM = FVector2D::CrossProduct(Road.Tangent, FVector2D(Position) - Road.Point) * 0.01;
        TStaticArray<TourAI::FCarKinematicInput, 16> NearbyKin;
        int32 NumNearby = 0;
        if (RaceCars.Num() > 1 && CarTrackStates.Num() == RaceCars.Num())
        {
            for (int32 J = 0; J < CarTrackStates.Num() && NumNearby < 16; ++J)
            {
                const auto& Other = CarTrackStates[J];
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
        }

        TourAI::FCooldownCruiseInput CoolIn;
        CoolIn.Route = &Route;
        CoolIn.SharedPlan = SharedHighBrakePlan.IsValid()
            ? &SharedHighBrakePlan
            : ((Racer && Racer->SharedPlan.IsValid()) ? &Racer->SharedPlan : nullptr);
        CoolIn.RoadAlongCm = Road.Along;
        CoolIn.RoadEdge = Road.Edge;
        CoolIn.TrackHalfWidthM = HalfWCm * 0.01;
        CoolIn.CarHalfWidthM = Racer ? Racer->Car.HalfWidth : 1.0;
        CoolIn.EgoStationM = Road.Along * 0.01;
        CoolIn.EgoLateralM = EgoLatM;
        CoolIn.SpeedMps = Velocity.Size2D();
        CoolIn.MaxCruiseSpeedKph = TourRace::FinishConstants::CooldownMaxSpeedKph;
        CoolIn.EffectiveBrakeDecelMps2 = Racer
            ? Racer->BuildCapabilityView(FMath::Max(15.0, Velocity.Size2D())).EffectiveBrakeDecelMps2
            : 13.5;
        CoolIn.NearbyCars = NumNearby > 1 ? NearbyKin.GetData() : nullptr;
        CoolIn.NumNearbyCars = NumNearby;
        CoolIn.EgoCarIndex = DriverIdentity.CarIndex;

        const TourAI::FCooldownCruiseOutput CoolOut =
            TourAI::FTourAILongitudinalArbitrator::EvaluateCooldownCruise(CoolIn);

        const double LookAhead = FMath::Clamp(Speed * 13., 950., 2100.);
        const FVector2D AimCenter = Route.At(Road.Along + LookAhead);
        const FVector2D AimFwd = (Route.At(Road.Along + LookAhead + 200.) - Route.At(Road.Along + LookAhead - 200.)).GetSafeNormal();
        const FVector2D AimRight(-AimFwd.Y, AimFwd.X);
        const FVector2D Rear = FVector2D(Position - Forward * Layout.Rear);
        const FVector2D Delta = (AimCenter + AimRight * (CoolOut.AvoidLateralM * 100.0)) - Rear;
        const double Lateral = Delta | FVector2D(GetActorRightVector());
        const double Requested = FMath::RadiansToDegrees(FMath::Atan2(2. * Layout.Base() * Lateral, FMath::Max(1.0, Delta.SizeSquared())));
        const float InputAi = FMath::Clamp(float(Requested / FMath::Max(0.5f, Limit)), -1.f, 1.f);

        if (bSpectateCar0Cooldown)
        {
            if (Blend > 1.e-4f)
            {
                Pedal = FMath::Lerp(Pedal, CoolOut.Throttle, Blend);
                Brake = FMath::Lerp(Brake, CoolOut.Brake, Blend);
                if (CoolOut.bEmergencyCornerBraking)
                {
                    Brake = FMath::Max(Brake, CoolOut.Brake);
                    Pedal = 0.f;
                }
                TargetSpeed = FMath::Lerp(TargetSpeed, CoolOut.TargetSpeedKph, double(Blend));
            }
        }
        else if (Blend <= 1.e-4f)
        {
            // Phase 1 momentum-preservation window (0.00 - 0.65 s): keep crossing velocity,
            // while respecting emergency T1 safety braking if approaching a corner at 270+ kph!
            const double EdgeFrac = Road.Distance / FMath::Max(100.0, HalfWCm);
            if (EdgeFrac > 0.72)
            {
                const float EdgeGuard = float(FMath::SmoothStep(0.72, 0.96, EdgeFrac));
                Input = FMath::Lerp(Input, InputAi, EdgeGuard);
            }
            Brake = CoolOut.bEmergencyCornerBraking ? FMath::Max(Brake, CoolOut.Brake) : FMath::Min(Brake, 0.15f);
        }
        else
        {
            // Smooth lift-off & SmoothStep control handoff to unified SharedHighBrakePlan cooldown cruise.
            const float PlayerThr = Pedal * (1.f - Blend);
            const float PlayerBrk = FMath::Min(Brake, 0.20f) * (1.f - Blend);
            Pedal = FMath::Lerp(PlayerThr, CoolOut.Throttle, Blend);
            Brake = FMath::Lerp(PlayerBrk, CoolOut.Brake, Blend);
            if (CoolOut.bEmergencyCornerBraking)
            {
                Brake = FMath::Max(Brake, CoolOut.Brake);
                Pedal = 0.f;
            }
            Input = FMath::Lerp(Input, InputAi, Blend);
        }
    }
    if (bAutoDrive)
    {
        PeakThrottle = FMath::Max(PeakThrottle, Pedal);
        PeakBrake = FMath::Max(PeakBrake, Brake);
        PeakSpeed = FMath::Max(PeakSpeed, Speed);
    }
    if (bLapTest || bAutoDrive)
    {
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
#if WITH_DEV_AUTOMATION_TESTS
    if (GroundCheck) GroundCheck->Drive(Input, Pedal, Brake);
#endif
    if (bCooldownCruise)
    {
        CountersteerAssistState.Reset();
        Steer = FMath::FInterpTo(Steer, Input * Limit, Dt, 7.f);
        ManualDriverSteerDeg = Steer;
    }
    else if (bWheelInputActive)
    {
        CountersteerAssistState.Reset();
        Steer = WheelDirectSteerDeg;
        ManualDriverSteerDeg = Steer;
    }
    else if (ManualUltra)
    {
        // Filter normalized [-1, +1] steering command through ManualSteer
        // (rates 5.25/18/22/16 s^-1 are normalized, not degrees/s), then scale
        // by the physical speed-dependent road-wheel limit.
        // Physics 2.1 Pillar 2 (P1): GT3 uses the single live-grip envelope + smooth
        // high-speed rate damping (no stacked 0.54 attenuation); SU7 preserves legacy path.
        const double YawRateRadS = SteerYawRateRadS;
        const double SideslipRad = SteerSideslipRad;
        const bool bUseUnifiedGt3Steer = (bGT3 && !bPhysicsCompat);
        if (bUseUnifiedGt3Steer)
        {
            TourSteering::ApplyHighSpeedRateDamping(SteeringFilter, Velocity.Size2D(),
                double(Input), YawRateRadS, SideslipRad);
        }
        const float ScaledInput = bUseUnifiedGt3Steer
            ? Input
            : float(TourSteering::SpeedScaledDemand(Input, Velocity.Size2D(), YawRateRadS, SideslipRad));
        if (Settings.CountersteerAssist != TourSteering::ECountersteerAssist::Off && !bMenuBlocking)
        {
            const float CurrentNorm = FMath::Clamp(ManualDriverSteerDeg / FMath::Max(.1f, Limit), -1.f, 1.f);
            const float NextNorm = TourDrive::ManualSteer(CurrentNorm, ScaledInput, Dt, Controls.Keys != 0.f, SteeringFilter);
            ManualDriverSteerDeg = NextNorm * Limit;
            TourSteering::FCountersteerAssistInput CsIn;
            CsIn.Mode = Settings.CountersteerAssist;
            CsIn.DriverSteerRad = FMath::DegreesToRadians(double(ManualDriverSteerDeg));
            CsIn.SpeedMps = Velocity.Size2D();
            CsIn.SideslipRad = SideslipRad;
            CsIn.YawRateRadS = YawRateRadS;
            CsIn.PhysicalSteerLimitRad = FMath::DegreesToRadians(double(Limit));
            CsIn.WheelbaseM = bGT3 ? TireState.Profile.WheelbaseM : (.01 * Layout.Base());
            CsIn.RearAxleArmM = .01 * Layout.Rear;
            CsIn.Dt = double(Dt);
            const TourSteering::FCountersteerAssistOutput CsOut =
                TourSteering::StepCountersteerAssist(CountersteerAssistState, CsIn);
            Steer = float(FMath::RadiansToDegrees(CsOut.OutputSteerRad));
        }
        else
        {
            // Off mode: 100% bit-identical to pre-P5 steering.
            CountersteerAssistState.Reset();
            const float CurrentNorm = FMath::Clamp(Steer / FMath::Max(.1f, Limit), -1.f, 1.f);
            const float NextNorm = TourDrive::ManualSteer(CurrentNorm, ScaledInput, Dt, Controls.Keys != 0.f, SteeringFilter);
            Steer = NextNorm * Limit;
            ManualDriverSteerDeg = Steer;
        }
    }
    else if (Racer)
    {
        CountersteerAssistState.Reset();
        Steer = Input * Limit;
        ManualDriverSteerDeg = Steer;
    }
    else
    {
        CountersteerAssistState.Reset();
        Steer = FMath::FInterpTo(Steer, Input * Limit, Dt, 7.f);
        ManualDriverSteerDeg = Steer;
    }
    ThrottleInput = Pedal;
    BrakeInput = Brake;
    // The front tires use the filtered angle, which can lag a reversal.
    SteeringInput = bAutoDrive ? FMath::Clamp(Steer / Limit, -1.f, 1.f) : Input;
    bRunning |= !bStartHold && (Pedal > .05f || Speed > 1.);
    TourDrive::FTrackLimitsSample LimitsSample;
    bool OnRoad = true;
    if (!bStraight)
    {
        LimitsSample = UpdateCarTrackLimitsDetailed(Dt, Position, Forward, Road.Edge, bRunning && !bStartHold);
        OnRoad = LimitsSample.bOnTrack;
    }
    const bool bRecoveryPromptContextActive = Live && !bStraight && !bMenuBlocking && !bStartHold
        && !IsSpectatorSession() && !IsFinishSequenceActive() && !IsCheckeredBannerActive() && !IsRaceResultsOpen();
    TourTrackRecovery::FEligibilityInput RecoveryIn;
    if (bRecoveryPromptContextActive && BuildTrackRecoveryInput(RecoveryIn))
    {
        bTrackRecoveryEligible = TourTrackRecovery::UpdatePromptState(TrackRecoveryPrompt, double(Dt), RecoveryIn);
    }
    else
    {
        ResetTrackRecoveryPrompt();
    }
#if WITH_DEV_AUTOMATION_TESTS
    if (!bTrackRecoveryEligible && bRecoveryPromptContextActive)
    {
        double RecoverHintAt = -1.;
        if (!GIsEditor && FParse::Value(FCommandLine::Get(), TEXT("TourHudRecoverHintAt="), RecoverHintAt)
            && RecoverHintAt >= 0. && Time >= RecoverHintAt)
        {
            bTrackRecoveryEligible = true;
        }
    }
#endif
    const int32 PreviousCount = Lap.Count;
    if (!bStraight)
    {
        TickCarStewardAndLap(Dt, Position, Velocity, Road, LimitsSample, bRunning && !bStartHold);
    }
    if (bAutoDrive && !bStartHold)
    {
        Leftmost = FMath::Min(Leftmost, SteeringInput);
        Rightmost = FMath::Max(Rightmost, SteeringInput);
        // Use signed lap progress so rocking back and forth cannot mask a stall.
        if (Lap.Count != PreviousCount || Lap.Progress >= LastProgress + 200. || ((FVector2D(Velocity) | Road.Tangent) > 2.5))
        {
            if (Lap.Count != PreviousCount || Lap.Progress >= LastProgress + 200.)
                LastProgress = Lap.Progress;
            StalledSeconds = 0;
        }
        else StalledSeconds += Dt;
        const bool bNeedsAiRecovery = PrimaryAiRecOut.bRecovering
            || (IsRaceCountingMode() ? (Road.Distance > 1500.0) : !Lap.bValid)
            || Position.Z < Route.FallOutFloorZCm() || StalledSeconds > 5.;
        if (bNeedsAiRecovery)
        {
            if (!bRecovering)
            {
                UE_LOG(LogTemp, Warning, TEXT("TOUR AI recovery phase=%d station=%.1f m error=%.2f m stalled=%.2f s"),
                    int32(PrimaryAiRecOut.Phase), Road.Along * .01, Road.Distance * .01, StalledSeconds);
                Instruments.ResetHudVisualHistory();
            }
            bRecovering = true;
            if (!IsRaceCountingMode()) Lap.bValid = false;
        }
        else bRecovering = false;
    }

    // Springs supply vertical load. Tire forces act at the contact patch so
    // braking and cornering transfer weight through the rigid body.
    int32 Contacts = 0;
    double MaxSlip = 0;
    double Kerb = 0.;
    TourSound::FFrame Sound;
    Body->SetBrakeIntensity(BrakeInput);
    float CornerSpinRates[4] = {};
    TourUltra::FContact Patches[4];
    FVector Points[4], Longs[4], Lats[4];
    TourDrive::FWheelStep Steps[4];
    double GripBudget[4] = {}, BeyondEdge[4] = {}, WheelKerb[4] = {};
    const double BodyKg = bUltra ? TireState.Profile.MassKg : TourModeInternal::LegacyCarMassKg;
    // Only sweep mounts near a surface transition or during rapid vertical motion.
    const bool NearEdge = !bStraight && Road.Distance + 200. + 100. * Velocity.Size2D() * Dt >= 600.;
    // In the transition envelope Chaos owns all four contacts, aero and
    // battery. Presentation consumes the last completed physics snapshot.
    // Circuit Ultra always runs on the Chaos substep solver so centerline and
    // edge/kerb contact use the same suspension and tire integration.
    // Wave 2B: Pass read-only 2048x64 FTourWetnessSnapshot into Chaos FControls (eliminating legacy
    // binary bWetMode ? 1 : 0 scalar override). Preserve legacy fallback ONLY when no snapshot is active
    // AND explicit legacy -TourBrakeMode=wet is enabled.
    const bool bLegacyWetFallback = !bLiveWetSnap && TireState.bBrakePackage && TireState.BrakeControllerConfig.bWetMode;
    const float Wetness = bLegacyWetFallback ? 1.f : 0.f;
    int32 ManualShift = PrimaryAiRecoveryShift;
    if (bGT3 && Live && !bMenuBlocking && !bAutoDrive)
    {
        if (Press(EKeys::LeftShift) || Press(EKeys::Gamepad_RightShoulder)) ManualShift = 1;
        else if (Press(EKeys::LeftControl) || Press(EKeys::Gamepad_LeftShoulder)) ManualShift = -1;
        else if (WheelShiftReq != 0) ManualShift = WheelShiftReq;
    }
    if (ManualShift != 0 && !ContactSim) TireState.PendingShiftRequest = ManualShift;
    if (ContactSim)
    {
        const float EffectiveFfbGain = float(Settings.FfbGain) * FMath::Clamp(FinishPresentation.HapticsGain, 0.f, 1.f);
        const bool bFfbActive = !bParticipantCar && Live && !bMenu && !IsSettingsOpen() && !IsPauseMenuOpen() &&
            !GIsAutomationTesting && !FApp::IsUnattended() && FApp::CanEverRender() && FApp::HasFocus() &&
            EffectiveFfbGain > TourHaptics::Defaults::MinActiveGain;
        ContactSim->SetFfbConfig(bFfbActive, EffectiveFfbGain, float(Settings.FfbDamping),
            Settings.bFfbInvert, float(Settings.FfbRoadDetail));
    }
    // Symmetric Human Car 0 Aero Parity (Item 327 Wave 2): compute exact aerodynamic wake via the
    // same FTourAISpatialField::ComputeMaxWakeDraft path as AI Car 1..7 when !bAutoDrive.
    double PrimaryDraft = 0.;
    if (bAutoDrive && Racer && RaceCars.Num() > 1)
    {
        PrimaryDraft = Racer->GetActiveAeroDraft();
    }
    else if (!bAutoDrive && !bStartHold && RaceCars.Num() > 1 && CarTrackStates.IsValidIndex(0) && Route.Length > 0.)
    {
        constexpr int32 MaxWakeCars = 16;
        TStaticArray<TourAI::FCarKinematicInput, MaxWakeCars> WakeCars;
        const int32 NumWakeCars = FMath::Min(CarTrackStates.Num(), MaxWakeCars);
        for (int32 K = 0; K < NumWakeCars; ++K)
        {
            const TourRace::FCarTrackState& St = CarTrackStates[K];
            WakeCars[K] = {};
            WakeCars[K].CarIndex = St.CarIndex;
            WakeCars[K].StationM = St.StationM;
            WakeCars[K].LateralM = St.LateralM;
            WakeCars[K].SpeedMps = St.SpeedMps;
            WakeCars[K].HalfWidthM = St.HalfWidthM;
            WakeCars[K].HalfLengthM = St.HalfLengthM;
            WakeCars[K].FrontOverhangM = St.FrontOverhangM;
            WakeCars[K].RearOverhangM = St.RearOverhangM;
        }
        PrimaryDraft = TourAI::FTourAISpatialField::ComputeMaxWakeDraft(
            WakeCars[0], WakeCars.GetData(), NumWakeCars, Route.Length * 0.01);
    }
    if (RaceCars.Num() > 1 || (bAutoDrive && Racer)) TireState.AeroDraft = PrimaryDraft;
    const bool bPrimaryShiftActive = bGT3 && (TireState.ShiftBlipTimer > 0. || TireState.ShiftEngageTimer > 0.);
    const double PrimaryLatAccelMps2 = Chassis->GetPhysicsAngularVelocityInRadians().Z * Velocity.Size2D();
    const int32 PrimaryAdvisoryShift = (bGT3 && bAutoDrive && Racer)
        ? Racer->ComputeAdvisoryShift(Road.Edge, Velocity.Size2D(), Brake, PrimaryLatAccelMps2,
            TireState.Gear, TireState.Profile.WheelRadiusM, TireState.Profile.FinalDrive,
            TireState.Profile.GearRatios, 6, TireState.Profile.RedlineRpm, bPrimaryShiftActive)
        : 0;
    const TourSettings::ETourDamageMode PrimarySessionDmgMode =
        (bParticipantCar || IsSpectatorSession()) && Settings.DamageMode == TourSettings::ETourDamageMode::Realistic
        ? TourSettings::ETourDamageMode::Light
        : Settings.DamageMode;
    TireState.DamageState.SetMode(bStraight
        ? TourDamage::EDamageMode::Off
        : static_cast<TourDamage::EDamageMode>(PrimarySessionDmgMode));

    const TourTrackRegistry::FTourTrackDescriptor& PrimaryTrackDesc = TourTrackRegistry::ById(ActiveTrackId());
    FVector LiveWindWorldMps = FVector::ZeroVector;
    float LiveWindGustAlpha = 0.f;
    double WeatherAmbientTempC = TourPhysics::FTrackEnvironment::UnsetTempSentinelC;
    bool bHasWeatherAmbient = false;
    if (!bStraight && !bStraightTest)
    {
        if (const UWorld* WxWorld = GetWorld())
        {
            if (const UTourWeatherSubsystem* WxSub = WxWorld->GetSubsystem<UTourWeatherSubsystem>())
            {
                const TourWeather::FTourWeatherVisualState& WxVis = WxSub->GetVisualState();
                LiveWindWorldMps = FVector(double(WxVis.WindVelocityMps.X), double(WxVis.WindVelocityMps.Y), 0.0);
                LiveWindGustAlpha = FMath::Clamp(WxVis.WindGustAlpha, 0.f, 1.f);
                WeatherAmbientTempC = double(WxVis.AmbientTempC);
                bHasWeatherAmbient = true;
            }
        }
    }
    // Physics 2.1 Pillar 3 + Post-2.1 Parity SSOT: identical ResolveTrackEnvironment across Car 0 & AI Cars 1..11.
    const TourPhysics::FTrackEnvironment TrackEnv = TourAero::ResolveTrackEnvironment(
        PrimaryTrackDesc.AltitudeM, WeatherAmbientTempC, bHasWeatherAmbient, bGT3 && !bStraight);
    const double LiveAirDensityKgM3 = TrackEnv.AirDensityKgM3;
    Instruments.Weather.WindWorldMps = FVector2f(float(LiveWindWorldMps.X), float(LiveWindWorldMps.Y));
    Instruments.Weather.WindSpeedMps = Instruments.Weather.WindWorldMps.Size();
    Instruments.Weather.WindGustAlpha = LiveWindGustAlpha;
    Instruments.Weather.AirDensityKgM3 = float(LiveAirDensityKgM3);
    Instruments.Weather.AltitudeM = float(PrimaryTrackDesc.AltitudeM);
    if (bGT3 && !bStraight)
    {
        TireState.AeroAirDensityKgM3 = LiveAirDensityKgM3;
        TireState.AeroWindWorldMps = LiveWindWorldMps;
        TireState.TrackAmbientTempC = TrackEnv.AmbientTempC;
    }
    // Physics 1.7 Wave 1A: Session-scoped MFD frame-boundary sync (after ContactSim->Finish(),
    // before ContactSim->Begin(); zero INI writes, zero AI replan, 0-ULP when unedited).
    SyncMfdToPhysics();

    TourContact::FControls PrimaryControls{Pedal, Brake, Steer, GripScale, Wetness, ManualShift};
    PrimaryControls.WetnessSnapshot = bLiveWetSnap ? ActiveWetSnap : nullptr;
    PrimaryControls.bLegacyWetnessOverride = bLegacyWetFallback;
    PrimaryControls.AeroAirDensityKgM3 = LiveAirDensityKgM3;
    PrimaryControls.AeroWindWorldMps = (bGT3 && !bStraight) ? LiveWindWorldMps : FVector::ZeroVector;
    if (bGT3 && !bStraight)
    {
        PrimaryControls.AmbientTempC = TrackEnv.AmbientTempC;
    }
    auto ApplyPrimaryAI2Controls = [](auto& Controls, double Draft, int32 AdvShift, bool bHold)
    {
        if constexpr (requires { Controls.AeroDraft; })
            Controls.AeroDraft = FMath::Clamp(Draft, 0., 1.);
        if constexpr (requires { Controls.AdvisoryShiftRequest; })
            Controls.AdvisoryShiftRequest = AdvShift;
        if constexpr (requires { Controls.bStartHold; })
            Controls.bStartHold = bHold;
    };
    ApplyPrimaryAI2Controls(PrimaryControls, PrimaryDraft, PrimaryAdvisoryShift, bStartHold);
    const bool Scheduled = ContactSim && ContactSim->Begin(true, Road.Edge, PrimaryControls);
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
    }
    else
    {
        for (int32 I = 0; I < 4; ++I)
        {
            const bool Front = I < 2;
            const FVector Hub = T.TransformPosition(Layout.Axle(I));
            const FVector At = Chassis->GetPhysicsLinearVelocityAtPoint(FVector(Hub.X, Hub.Y, 0.)) * .01;
            const double Static = BodyKg * 9.81 * (Front ? Layout.Rear : Layout.Front) / (2. * Layout.Base());
            if (Front && bUltra && TireState.bSteeringActive)
            {
                TourSteering::FSteerGeometry SG;
                SG.WheelbaseM = .01 * Layout.Base();
                SG.TrackM = .02 * Layout.HalfTrack;
                SG.AckermannFactor = 1.;
                const auto Pair = TourSteering::Ackermann(FMath::DegreesToRadians(double(Steer)), SG);
                const bool bRight = Steer >= 0.f;
                const double Angle = FMath::Abs(Steer) < 1.e-5 ? 0. :
                    (I == 0 ? (bRight ? Pair.OuterRad : Pair.InnerRad) : (bRight ? Pair.InnerRad : Pair.OuterRad));
                Longs[I] = Forward.RotateAngleAxis(FMath::RadiansToDegrees(Angle), FVector::UpVector).GetSafeNormal2D();
            }
            else
                Longs[I] = Forward.RotateAngleAxis(Front ? Steer : 0.f, FVector::UpVector).GetSafeNormal2D();
            Lats[I] = FVector::CrossProduct(FVector::UpVector, Longs[I]);
            const double SpeedX = At.Dot(Longs[I]);
            const double Slip = TourVehicle::SlipAngle(At.Dot(Lats[I]), SpeedX);
            const bool FastVertical = FMath::Abs(At.Z) * 100. * Dt > 1.5;
            const FVector Delta = (NearEdge || FastVertical) ? Chassis->GetPhysicsLinearVelocityAtPoint(Hub) * Dt : FVector::ZeroVector;
            auto& Step = Steps[I];
            Step.Integrate(Circuit, Hub, Delta, Static, At.Z, [&](FVector Point, float Offset, double Load)
            {
    #if WITH_DEV_AUTOMATION_TESTS
                if (GroundCheck) GroundCheck->Support(I, Point, Offset);
    #endif
                const auto Patch = NearEdge ? Route.Project3D(Point, Road.Edge) : Road;
                const double HalfW = Route.HalfWidthAtEdge(Patch.Edge);
                const double Beyond = NearEdge ? Patch.Distance - HalfW : 0.;
                const bool Asphalt = Beyond <= 0.;
                BeyondEdge[I] += Load * Beyond;
                if (!Asphalt && Load > 0.)
                {
                    const double Across = FVector2D::CrossProduct(Patch.Tangent, FVector2D(Point) - Patch.Point);
                    const double Amount = Route.KerbAt(Patch.Along, Across, HalfW);
                    WheelKerb[I] += Load * Amount;
                    Kerb = FMath::Max(Kerb, Amount);
                }
                // At constant slip angle the lateral demand is linear in grip.
                // Average each sample's nonlinear load capacity before motor allocation.
                if (bUltra)
                {
                    GripBudget[I] += TourTire::GripAtLoad(Load,
                        Asphalt ? TourTire::ESurface::DryAsphalt : TourTire::ESurface::Grass, 0., TireState.Params);
                    return FVector2D::ZeroVector;
                }
                GripBudget[I] += Load * (Asphalt ? 1.34 : .61);
                const double Power = Front ? 0. : Pedal * FMath::Min(4400., 175000. / FMath::Max(1., FMath::Abs(SpeedX)));
                const double Retard = (Brake * (Front ? 5500. : 4100.) + 60.) * FMath::Clamp(SpeedX * 1.7, -1., 1.);
                return TourDrive::ContactForce(Load, Power - Retard, Slip, Asphalt);
            }, BodyKg / TourModeInternal::LegacyCarMassKg, bUltra);
    #if WITH_DEV_AUTOMATION_TESTS
            if (GroundCheck) GroundCheck->StepResult(I, Step.Count, Step.Fraction, Step.Force.Z);
    #endif
            if (Step.Fraction <= 0.)
            {
                Instruments.Tires[I].Update(Dt, 0., 0., 0.);
                continue;
            }
            ++Contacts;
            MaxSlip = FMath::Max(MaxSlip, FMath::Abs(Slip));
            Points[I] = FVector(Hub.X, Hub.Y, Step.Height);
            const double Weight = FMath::Max(1., Step.Force.Z * Step.Count);
            BeyondEdge[I] /= Weight;
            WheelKerb[I] /= Weight;
            GripBudget[I] /= Step.Count;
            const double BaseLoad = Step.Fraction > 0. ? Step.Force.Z / Step.Fraction : 0.;
            Patches[I] = {BaseLoad, SpeedX, Slip, BeyondEdge[I] <= 0., GripScale, GripBudget[I]};
            Patches[I].TravelM = Step.TravelM;
            Patches[I].VcompMps = Step.VcompMps;
            Patches[I].SpringN = Step.SpringN;
            Patches[I].DamperN = Step.DamperN;
            Patches[I].BumpStopN = Step.BumpStopN;
            Patches[I].SurfaceKind = (bUltra && TireState.bSurfaceActive) ?
                (Patches[I].Asphalt ? 0 : (WheelKerb[I] > .25 ? 2 : 3)) : -1;
            Patches[I].Wetness = Wetness;
        }
        if (bUltra)
        {
            double Tr[4] = {}, Ld[4] = {}, Arb[4] = {};
            for (int32 I = 0; I < 4; ++I)
            {
                Tr[I] = Steps[I].Fraction > 0. ? Steps[I].TravelM : -TourVehicle::TravelLimit;
                Ld[I] = Steps[I].Fraction > 0. ? Patches[I].LoadN : 0.;
            }
            TourVehicle::AntiRoll(BodyKg / TourModeInternal::LegacyCarMassKg, Tr, Ld, Arb);
            for (int32 I = 0; I < 4; ++I)
            {
                if (Steps[I].Fraction <= 0.) continue;
                Patches[I].LoadN = Ld[I];
                Patches[I].ArbN = Arb[I];
                GripBudget[I] = TourTire::GripAtLoad(Ld[I],
                    Patches[I].Asphalt ? TourTire::ESurface::DryAsphalt : TourTire::ESurface::Grass, 0., TireState.Params);
                Patches[I].MeanGripN = GripBudget[I];
            }
        }
        if (bUltra)
        {
            if (TireState.bAeroGT)
            {
                const FVector Up = GetActorUpVector(), Right = GetActorRightVector(), Fwd2 = Forward.GetSafeNormal2D();
                TireState.AeroRideHeightFrontM = FMath::Clamp(.10 - .5 * (Patches[0].TravelM + Patches[1].TravelM), .015, .45);
                TireState.AeroRideHeightRearM = FMath::Clamp(.10 - .5 * (Patches[2].TravelM + Patches[3].TravelM), .015, .45);
                TireState.AeroPitchRad = FMath::Asin(FMath::Clamp(Forward.Z, -.35, .35));
                TireState.AeroRollRad = FMath::Atan2(-Right.Z, FMath::Max(.1, Up.Z));
                TireState.AeroYawRad = FMath::Atan2(Velocity | Right, FMath::Max(1., FMath::Abs(Velocity | Fwd2)));
            }
            TireState.AssistYawRateRad = Chassis->GetPhysicsAngularVelocityInRadians().Z;
            TireState.AssistSteerRad = FMath::DegreesToRadians(double(Steer));
            TireState.AssistSideslipRad = FMath::Atan2(Velocity | GetActorRightVector(),
                FMath::Max(1., FMath::Abs(Velocity | Forward.GetSafeNormal2D())));
            Powertrain = TourUltra::Step(Patches, Velocity.Size2D(), Pedal, Brake, Battery, &TireState, Dt);
        }
        if (ContactSim)
        {
            ContactSim->Contacts = Contacts;
            ContactSim->Slip = MaxSlip;
            ContactSim->Kerb = Kerb;
            for (int32 I = 0; I < 4; ++I)
            {
                ContactSim->Patches[I] = Patches[I];
                ContactSim->Beyond[I] = BeyondEdge[I];
                ContactSim->Amount[I] = WheelKerb[I];
            }
        }
    }
    for (int32 I = 0; I < 4; ++I)
    {
        if (!Scheduled && Steps[I].Fraction <= 0.) continue;
        const auto& Patch = Patches[I];
        const double Static = BodyKg * 9.81 * (I < 2 ? Layout.Rear : Layout.Front) / (2. * Layout.Base());
        const auto& Tire = Powertrain.Wheel[I];
        const FVector2D Force = bUltra ? FVector2D(Tire.LongitudinalN(), Tire.LateralN) : FVector2D(Steps[I].Force);
        const double GripN = bUltra ? Tire.GripN : GripBudget[I];
        const double CornerR = bGT3 ? TireState.Profile.WheelRadiusForCorner(I) : TireState.Profile.WheelRadiusM;
        const double PhysOmega = (bUltra && TireState.bWheelDynamics && !TireState.bPhysicsCompat)
            ? Tire.WheelOmegaRad
            : (bUltra ? (Tire.TreadMps / FMath::Max(.1, CornerR)) : (Patch.SpeedMps * 100. / Layout.Radius));
        const double SpinRate = PhysOmega * Steps[I].Fraction;
        Sound.Road.AddWheel(Patch.LoadN / Static, Patch.SlipAngleRad, Brake,
            BeyondEdge[I], WheelKerb[I], bUltra ? FMath::Abs(Powertrain.Wheel[I].SlipRatio) : -1.);
        Instruments.Tires[I].Update(Dt, Patch.LoadN / Static, Force.Size() / FMath::Max(1., GripN), Patch.SlipAngleRad);
        if (Scheduled) continue;
        {
            TourSlip::FWheelSlipVfxAudioState WState;
            WState.ContactPointCm = FVector3f(Points[I]);
            WState.ContactNormal = FVector3f::UpVector;
            WState.WheelLongAxis = FVector3f(Longs[I]);
            WState.WheelVelWorldMps = FVector3f(Velocity);
            WState.WheelRadiusM = float(CornerR);
            WState.WheelOmegaRad = float(PhysOmega);
            WState.RoadSpeedMps = float(Patch.SpeedMps);
            WState.VSlipLatMps = float(Velocity | Lats[I]);
            TourSlip::ComputeSlipVelocities(WState);
            WState.SlipRatio = float(bUltra ? (TireState.bWheelDynamics ? Tire.WheelSlipMeasured : Tire.SlipRatio) : 0.);
            WState.SlipAngleRad = float(bUltra ? Tire.SlipAngleEffRad : Patch.SlipAngleRad);
            WState.EffectiveAlphaPeakRad = float(FMath::DegreesToRadians(FMath::Max(1., Tire.EffectiveAlphaPeakDeg)));
            WState.FzN = float(FMath::Max(0., Patch.LoadN));
            WState.SlipPowerW = float(FMath::Abs(Force.X * double(WState.VSlipLonMps)) + FMath::Abs(Force.Y * double(WState.VSlipLatMps)));
            WState.T_flash = float(Tire.TireFlashTempC);
            WState.T_bulk = float(Tire.TempC);
            WState.TireWidthM = float(Layout.TireWidthForCorner(I));
            WState.KerbFraction = float(FMath::Clamp(WheelKerb[I], 0., 1.));
            WState.SurfaceKind = TourContact::ResolveSlipSurfaceKind(Patch.SurfaceKind, Patch.Asphalt, Patch.Wetness);
            WState.bSupported = (Steps[I].Fraction > 0. && Patch.LoadN > 1.) ? 1u : 0u;
            WState.bLocked = (bUltra && (Tire.bWheelLocked || Tire.bBrakeLocked)) ? 1u : 0u;
            WState.bWheelSpinning = (bUltra && Tire.bWheelSpinning) ? 1u : 0u;
            WState.bDrivenWheel = (bGT3 ? TireState.Profile.IsDrivenWheel(I) : true) ? 1u : 0u;
            TourSlip::ComputeNormalizedIntensities(WState);
            WheelSlipState[I] = WState;
        }
        Chassis->AddForceAtLocation((Longs[I] * Force.X + Lats[I] * Force.Y + FVector::UpVector * Patch.LoadN) * 100., Points[I]);
        CornerSpinRates[I] = float(FMath::Abs(SpinRate));
        Spin[I] = FMath::Fmod(Spin[I] + FMath::RadiansToDegrees(SpinRate * Dt), 360.);
        if (Spin[I] < 0.f) Spin[I] += 360.f;
    }
    if (Live && !bStraight)
    {
        if (bUltra)
        {
            TourBrakePlanner::FBrakeEnvelope CueEnv = TourBrakePlanner::FBrakeEnvelope::GT3Race();
            CueEnv.MassKg = BodyKg;
            CueEnv.AirDensity = (bGT3 && FMath::IsFinite(TireState.AeroAirDensityKgM3) && TireState.AeroAirDensityKgM3 > 0.)
                ? TireState.AeroAirDensityKgM3 : TourUltra::FSpec::AirDensity;
            CueEnv.LoadRefN = TireState.Compound.LoadRefN;
            CueEnv.FrontLoadRefN = TireState.FrontLoadRefN;
            CueEnv.RearLoadRefN = TireState.RearLoadRefN;
            CueEnv.LoadSlope = TireState.Compound.LoadSlope;
            CueEnv.WheelRadiusM = TireState.Profile.WheelRadiusM;
            CueEnv.WheelbaseM = TireState.Profile.WheelbaseM;
            CueEnv.StaticFrontShare = TireState.Profile.StaticFrontShare;
            const TourAero::FAeroMap CueAeroMap = bGT3
                ? TourAero::FAeroMap::ForVehicle(TireState.Profile, TireState.AeroTrimPackage, TireState.BrakeDuctOpening)
                : TourAero::FAeroMap::Production();
            CueEnv.FrontAeroBalance = bGT3 ? CueAeroMap.FrontBalance : TireState.Profile.FrontAeroBalance;
            CueEnv.BrakeFrontShare = CueEnv.FrontAeroBalance;
            CueEnv.CgHeightM = bGT3
                ? FMath::Max(TourBrakePlanner::BrakeCueCalibration::MinCueCgHeightM,
                    TireState.Profile.CgHeightM - TourBrakePlanner::BrakeCueCalibration::Gt3BrakingDiveCgDropM)
                : FMath::Max(TourBrakePlanner::BrakeCueCalibration::MinCueCgHeightM,
                    TireState.Profile.CgHeightM);
            CueEnv.BaseClA = bGT3 ? CueAeroMap.DownArea : TourUltra::FSpec::DownArea;
            CueEnv.BrakeDeltaClA = bGT3 ? 0. : TireState.AeroBrakeSpec.BrakeDeltaClA * TourBrakePlanner::BrakeCueCalibration::ActiveAeroCueFraction;
            CueEnv.BaseCdA = bGT3 ? CueAeroMap.EffectiveStraightCdA() : TourUltra::FSpec::CdA;
            CueEnv.BrakeDeltaCdA = bGT3 ? 0. : TireState.AeroBrakeSpec.BrakeDeltaCdA * TourBrakePlanner::BrakeCueCalibration::ActiveAeroCueFraction;
            CueEnv.BrakeTorqueFrontNm = TourBrakeHardware::FullPedalTorqueNm(TireState.BrakeControllerConfig.Hardware, true);
            CueEnv.BrakeTorqueRearNm = TourBrakeHardware::FullPedalTorqueNm(TireState.BrakeControllerConfig.Hardware, false);
            // Pillar 3: bump-immune compound/surface/thermal/wear grip (m/s^2) instead of
            // instantaneous sum(Wheel.GripN)/BodyKg which dipped over 3D crests & road roughness.
            double MeanThermalWearScale = 0.;
            for (const auto& Tire : Powertrain.Wheel)
                MeanThermalWearScale += FMath::Clamp((FMath::IsFinite(Tire.MuScale) && Tire.MuScale > 0.) ? Tire.MuScale : 1., 0.35, 1.15);
            MeanThermalWearScale *= 0.25;
            double CueBaseMu = TireState.Compound.DryMu;
            double CueHydroScale = 1.0;
            const double CueNomLoadN = FMath::Max(500.0, TireState.Compound.LoadRefN);
            double MeanCueWear01 = 0.0;
            for (int32 C = 0; C < 4; ++C)
            {
                const double CornerWear = (bGT3 && TireState.bUseTireMF62 && !TireState.bPhysicsCompat)
                    ? FMath::Max(TireState.Tire[C].Wear, TireState.Thermal3Zone[C].MeanZoneWear())
                    : TireState.Tire[C].Wear;
                MeanCueWear01 += FMath::Clamp(CornerWear, 0.0, 1.0);
            }
            MeanCueWear01 *= 0.25;
            const TourWetPhysics::FTireWetDrainSpec CueDrainSpec =
                TourWetPhysics::ResolveWornDrainSpec(TireState.Compound.WetDrainSpec, MeanCueWear01);
            if (bLiveWetSnap)
            {
                const FVector2D CueRoadRight(-Road.Tangent.Y, Road.Tangent.X);
                const double CueLatM = ((FVector2D(Position) - Road.Point) | CueRoadRight) * 0.01;
                const double CueHalfWM = Route.HalfWidthAtEdge(Road.Edge) * 0.01;
                const TourWetness::FSurfaceWetnessSample CueWet = LiveWetView.QuerySurfaceWetnessAndGrip(
                    Road.Along * 0.01, CueLatM, CueHalfWM);
                CueBaseMu = FMath::Lerp(TireState.Compound.DryMu, TireState.Compound.WetMu, CueWet.WetnessFrac)
                    * CueWet.LocalMuScale;
                CueHydroScale = TourWetPhysics::ComputeHydroplaneGripScale(
                    Velocity.Size2D(), CueWet.WaterFilmMm, CueDrainSpec.NominalPressureKPa,
                    CueNomLoadN, CueNomLoadN, CueDrainSpec.VoidFraction,
                    CueDrainSpec.TreadDepthMm, CueDrainSpec.DrainThresholdMm);
            }
            else if (TireState.BrakeControllerConfig.bWetMode)
            {
                CueBaseMu = TireState.Compound.WetMu;
                CueHydroScale = TourWetPhysics::ComputeHydroplaneGripScale(
                    Velocity.Size2D(), TourAI::WetGripCal::LegacyStandingWaterProxyMm,
                    CueDrainSpec.NominalPressureKPa, CueNomLoadN, CueNomLoadN,
                    CueDrainSpec.VoidFraction, CueDrainSpec.TreadDepthMm,
                    CueDrainSpec.DrainThresholdMm);
            }
            const double SurfaceThermalMu = CueBaseMu * GripScale * CueHydroScale * MeanThermalWearScale;
            const double Grip = SurfaceThermalMu * 9.81;
            // Pillar 3: true net longitudinal acceleration (m/s^2) including aero drag, rolling resistance,
            // and 3D longitudinal grade instead of raw unresisted Powertrain.DriveN / BodyKg.
            const double RoadGrade = Route.GradeAt(Road.Along);
            const double NetAccelMps2 = (Powertrain.AppliedDriveN - Powertrain.DragN - Powertrain.RollingN) / BodyKg
                - 9.81 * FMath::Sin(FMath::Atan(RoadGrade));
            Cue.Update(Road.Along, Route.Length, FVector2D::CrossProduct(Road.Tangent, FVector2D(Position) - Road.Point) * .01,
                Velocity.Size2D(), Grip, NetAccelMps2, &CueEnv, TourDrive::FBrakeCueConfig{},
                SharedHighBrakePlan.IsValid() ? &SharedHighBrakePlan : nullptr);
            CueEnv.Mu = FMath::Clamp(SurfaceThermalMu, .35, 1.85);
            CueEnv.BrakeUse = TourDrive::FBrakeCueConfig{}.BrakeUse;
            CueEnv.LateralUse = TourDrive::FBrakeCueConfig{}.LateralUse;
            CueEnv.ReactionTimeS = TourDrive::FBrakeCueConfig{}.ReactionTimeS;
            LastCueBrakeEnv = CueEnv;
        }
        // Sample commands and location before physics. For a solver-owned
        // step wait for its actual tire forces before writing this same row.
        if (Scheduled && ManualLog.File)
        {
            ManualLog.At = T;
            ManualLog.YawRate = Chassis->GetPhysicsAngularVelocityInDegrees().Z;
            ManualLog.Pending = Dt;
        }
        else RecordManual(TEXT("sample"), Dt, Contacts, MaxSlip);
    }
    if (!Scheduled) Body->SetWheelSpinSpeeds(CornerSpinRates);
    if (bUltra)
    {
        const TourSteering::FEpsParams EpsParams = TourSteering::FEpsParams::ForVehicle(
            bGT3 ? CarSpec.Model : ETourVehicleId::Su7Ultra);
        double BaseTorqueNm = 0.;
        double BaseNorm = 0.;
        if (Scheduled && TireState.bSteeringActive && !bPhysicsCompat)
        {
            // P2-7: Read HUD/telemetry FFB directly from the live 960 Hz FeedbackFromFrontAxle() output
            // (exact per-car SteeringRatio, TrailM, ScrubRadiusM, EPS curve, and gravel berm torque).
            BaseTorqueNm = Powertrain.SteeringWheelTorqueNm;
            BaseNorm = Powertrain.FfbNormalized;
        }
        else
        {
            const auto& SuspLut = bGT3
                ? TourContact::GetSuspensionLutForVehicle(CarSpec.Model)
                : TourContact::GetSuspensionLut();
            TourSteering::FSteerGeometry SG;
            SG.WheelbaseM = .01 * Layout.Base();
            SG.TrackM = .02 * Layout.HalfTrack;
            SG.SteeringRatio = (FMath::IsFinite(CarSpec.SteeringRatio) && CarSpec.SteeringRatio > 1.0)
                ? CarSpec.SteeringRatio
                : TourSteering::DefaultSteeringRatio;
            SG.MechanicalTrailM = .5 * (SuspLut.TrailM[0] + SuspLut.TrailM[1]);
            SG.ScrubRadiusM = .5 * (SuspLut.ScrubRadiusM[0] + SuspLut.ScrubRadiusM[1]);
            TourSteering::FAxleSteerForces Axle;
            Axle.LeftFxN = Powertrain.Wheel[0].LongitudinalN();
            Axle.LeftFyN = Powertrain.Wheel[0].LateralN;
            Axle.LeftAlignTorqueNm = Powertrain.Wheel[0].AlignTorqueNm;
            Axle.RightFxN = Powertrain.Wheel[1].LongitudinalN();
            Axle.RightFyN = Powertrain.Wheel[1].LateralN;
            Axle.RightAlignTorqueNm = Powertrain.Wheel[1].AlignTorqueNm;
            Axle.MeanSlipAngleRad = .5 * (Patches[0].SlipAngleRad + Patches[1].SlipAngleRad);
            const auto Fb = TourSteering::FeedbackFromFrontAxle(Axle, SG, Velocity.Size2D(), EpsParams);
            BaseTorqueNm = Fb.SteeringWheelTorqueNm;
            BaseNorm = Fb.FfbNormalized;
        }
        // Step 3 feedback: ABS/TC pulse overlaid on the physical steering
        // torque (bounded, presentation only; physics unaffected).
        double AbsPulse = 0.;
        if (Powertrain.bBrakeAbsActive || Powertrain.WheelLockedCount > .5)
        {
            const double Duty = FMath::Clamp(.25 * (Powertrain.Wheel[0].BrakeAbsDuty +
                Powertrain.Wheel[1].BrakeAbsDuty + Powertrain.Wheel[2].BrakeAbsDuty +
                Powertrain.Wheel[3].BrakeAbsDuty), TourModeDriveInternal::HudAbsPulseDutyMin, 1.);
            const double Hz = TourModeDriveInternal::HudAbsPulseBaseHz
                + TourModeDriveInternal::HudAbsPulseSpanHz * Duty;
            AbsPulse = TourModeDriveInternal::HudAbsPulseGain * Duty
                * FMath::Sin(Time * 2. * UE_DOUBLE_PI * Hz);
        }
        if (Powertrain.bAssistTcActive)
            AbsPulse += TourModeDriveInternal::HudTcPulseGain * FMath::Clamp(Powertrain.AssistDriveCut, 0., 1.) *
                FMath::Sin(Time * 2. * UE_DOUBLE_PI * TourModeDriveInternal::HudTcPulseHz);
        SteeringWheelTorqueNm = FMath::Clamp(
            BaseTorqueNm + AbsPulse * EpsParams.FfbPeakTorqueNm,
            -EpsParams.ServoTorqueLimitNm, EpsParams.ServoTorqueLimitNm);
        FfbNormalized = FMath::Clamp(BaseNorm + AbsPulse, -1., 1.);
    }
    UpdateGamepadHaptics(PC, Dt, Contacts, Patches);
    if (Scheduled)
    {
        if (ContactSim->SubstepsLast > 0) SolverSubsteps = ContactSim->SubstepsLast;
        if (PowerLog) SamplePower(Dt, Position, Velocity, Contacts, Patches, Road.Along);
    }
    else if (bUltra)
    {
        SolverSubsteps = 1;
        if (TireState.bAeroGT)
        {
            const FVector Up = GetActorUpVector(), Right = GetActorRightVector();
            for (int32 I = 0; I < 4; ++I)
                Chassis->AddForceAtLocation(-Up * Powertrain.AeroWheelDownN[I] * 100.,
                    T.TransformPosition(Layout.Axle(I)));
            Chassis->AddForce(Right * Powertrain.AeroSideN * 100.);
            Chassis->AddTorqueInRadians(FVector(0., 0., Powertrain.AeroYawMomentNm * 10000.));
        }
        Chassis->AddForce(-Velocity.GetSafeNormal2D() * Powertrain.DragN * 100.);
        if (!TireState.bAeroGT)
            Chassis->AddForceAtLocation(-GetActorUpVector() * Powertrain.DownN * 100.,
                Position + Forward * (.40 * Layout.Base() - Layout.Rear));
        if (PowerLog) SamplePower(Dt, Position, Velocity, Contacts, Patches, Road.Along);
        if (bStraightTest) FinishStraight(Time - Dt, Position, Velocity, Contacts);
    }
    else Chassis->AddForce(-Velocity * Velocity.Size() * 46.);

    if (!bPhoto)
    {
        UpdateChaseCamera(PC, Dt, Live, Kerb, Road);
        UpdateCarInstruments(Dt, Forward, Velocity, BodyKg, Pedal, GetFocusedCar() == this);
        BuildCarSoundFrame(Sound);
        LastSoundFrame = Sound;
        if (Body && bGT3)
        {
            TourExhaustBackfire::FTourExhaustBackfireTelemetry BackfireTel;
            BackfireTel.Rpm = Sound.Rpm;
            BackfireTel.RedlineRpm = Sound.RedlineRpm;
            BackfireTel.Throttle = Sound.Throttle;
            BackfireTel.Gear = Sound.Gear;
            BackfireTel.PhysicsShiftCut = Sound.PhysicsShiftCut;
            BackfireTel.PhysicsBlip = Sound.PhysicsBlip;
            BackfireTel.TurboBoostNorm = FMath::Max(Sound.TurboBoost, 0.0f);
            BackfireTel.VehicleSpeedMps = FMath::Max(0.0f, float(Speed) * (1.0f / 3.6f));
            BackfireTel.bPhysicsGearbox = Sound.bPhysicsGearbox;
            BackfireTel.bPhysicsLimiter = Sound.bPhysicsLimiter;
            BackfireTel.bAllowOverrunPops = !IsStartHoldActive();
            const FVector CamWorldPos = Camera ? Camera->GetComponentLocation() : GetActorLocation();
            const float DistToCamCm = float(FVector::Dist(Body->GetActorLocation(), CamWorldPos));
            const FVector CamLocalPos = Body->GetActorTransform().InverseTransformPosition(CamWorldPos);
            Body->UpdateExhaustBackfire(BackfireTel, Dt, DistToCamCm, &CamLocalPos);
            if (const UTourExhaustBackfireComponent* BackfireComp = Body->GetExhaustBackfireComponent())
            {
                Sound.BackfireEventId = BackfireComp->GetBackfireEventId();
                Sound.BackfireTriggerKind = static_cast<uint8>(BackfireComp->GetLastBackfireTriggerKind());
                Sound.BackfireIntensity = BackfireComp->GetLastBackfireIntensity();
                LastSoundFrame.BackfireEventId = Sound.BackfireEventId;
                LastSoundFrame.BackfireTriggerKind = Sound.BackfireTriggerKind;
                LastSoundFrame.BackfireIntensity = Sound.BackfireIntensity;
            }
        }
        PublishFocusedAudio();
        Instruments.UpdateSplit(Lap, Route.Length);
        // Active physical suspension already heaves, rolls, and pitches the Chaos
        // chassis; suppress cosmetic camera BodyHeave and BodyLean so the shell
        // never sinks an extra -8.2 mm into wheels or kerbs.
        double VisualHeaveCm = 0.;
        FRotator VisualLean = FRotator::ZeroRotator;
        TourDrive::ResolveCosmeticBodyOffset(bUltra && !TireState.bPhysicsCompat,
            Chase.BodyHeave, Chase.BodyLean, VisualHeaveCm, VisualLean);
        Body->GetRootComponent()->SetRelativeLocationAndRotation(FVector(0., 0., VisualHeaveCm), VisualLean);
    }
    UpdateInspectAndPhotoCamera(PC, Dt, Live, bReference, bKerbGrassPhotos, bCircuitPhotos);

    if ((bLapTest || bProbe || bAutoDrive) && Contacts != 4) ++LostContactFrames;
    if (bAutoDrive)
    {
        PreviousSlip = MaxSlip;
        if (Racer && !bStartHold)
            RaceStats.Record(Dt, Lap.Count, Road.Along * .01, Speed, ThrottleInput, BrakeInput, SteeringInput,
                Racer->LastTelemetry, CurrentRacecraftState,
                IsValid(Circuit) ? Circuit->GetDescriptor().TelemetryZones : nullptr);
        if (Telemetry && !bStartHold) RecordFrame(Dt, Road, Contacts, MaxSlip, !Lap.bValid, Patches);
        if (Lap.Count != PreviousCount)
        {
            UE_LOG(LogTemp, Display, TEXT("TOUR AI lap=%d time=%.3f s maxKph=%.1f maxError=%.3f m contactLoss=%d RTmax=%.2f LTmax=%.2f steer=%.2f..%.2f edgeExc=%+.3f m asphaltExc=%+.3f m"),
                Lap.Count, Lap.Last, PeakSpeed, MaxDeviation * .01, LostContactFrames, PeakThrottle, PeakBrake, Leftmost, Rightmost,
                (bHasEdgeExcursionSample ? MaxEdgeExcursionCm : 0.) * .01,
                (bHasEdgeExcursionSample ? MaxAsphaltExcursionCm : 0.) * .01);
        }
        if (IsSpectatorSession() && RaceCars.Num() > 1)
        {
            CheckMultiCarCompletion();
        }
        else if (AutoLapGoal > 0 && (Lap.Count >= AutoLapGoal || !Lap.bValid || Collisions || LostContactFrames
            || GetRaceElapsedSeconds() > 420. * AutoLapGoal || (Telemetry && Telemetry->IsError())))
        {
            const bool Recorded = !Telemetry || (Telemetry->Close() && CaptureStations.IsEmpty());
            const bool bEdgeOk = !bHasEdgeExcursionSample
                || TourDrive::FTrackLimits::PassesEdgeRelativeGate(Lap.bValid, MaxEdgeExcursionCm);
            const bool Ok = Recorded && Lap.bValid && !Collisions && Lap.Count >= AutoLapGoal && LostContactFrames == 0 && bEdgeOk
                && PeakThrottle > .5f && PeakBrake > .05f && Leftmost < -.05f && Rightmost > .05f;
            UE_LOG(LogTemp, Display, TEXT("TOUR AI %s laps=%d station=%.1f m time=%.3f s edgeExc=%+.3f m asphaltExc=%+.3f m"),
                Ok ? TEXT("PASS") : TEXT("FAIL"), Lap.Count, Road.Along * .01, Time,
                (bHasEdgeExcursionSample ? MaxEdgeExcursionCm : 0.) * .01,
                (bHasEdgeExcursionSample ? MaxAsphaltExcursionCm : 0.) * .01);
            FPlatformMisc::RequestExitWithStatus(false, Ok ? 0 : 1);
        }
    }
    // Same full-throttle lane change and brake schedule. Ultra reaches ~160 km/h
    // before the reversal and needs more than three seconds to stop.
    if (bProbe && Time - Dt + 1.e-6 >= (bUltra ? 10.5 : 9.))
    {
        const bool bSilverstoneProbe = bStraight || ActiveTrackId() == TourTrackRegistry::ETourCircuitId::SilverstoneGP;
        const double ProbeAlong = bSilverstoneProbe ? Position.X : Road.Along;
        const double ProbeOffsetCm = bSilverstoneProbe
            ? (Position.Y - TourModeInternal::GridOrigin.Y)
            : FVector2D::CrossProduct(Road.Tangent, FVector2D(Position) - Road.Point);
        const bool Ok = (!bUltra || (PeakSpeed > 140. && ProbeAlong - BrakeStation < 9500.))
            && LostContactFrames == 0 && PeakSpeed > 70. && Speed < 1. && BrakeStation > 0 && OnRoad && PeakYaw > 1.;
        UE_LOG(LogTemp, Display, TEXT("TOUR PROBE %s ticks=%d dtMs=%.4f..%.4f maxKph=%.3f yawDegS=%.3f offsetM=%.3f brakeXM=%.3f finalKph=%.3f contactLoss=%d"),
            Ok ? TEXT("PASS") : TEXT("FAIL"), Ticks, MinDt * 1000., MaxDt * 1000., PeakSpeed, PeakYaw, ProbeOffsetCm * .01,
            (ProbeAlong - BrakeStation) * .01, Speed, LostContactFrames);
        FPlatformMisc::RequestExitWithStatus(false, Ok ? 0 : 1);
    }
    if (bLapTest)
    {
        const bool bEdgeOk = !bHasEdgeExcursionSample
            || TourDrive::FTrackLimits::PassesEdgeRelativeGate(Lap.bValid, MaxEdgeExcursionCm);
        if (Lap.Count || Time > 420. || !Lap.bValid || !bEdgeOk)
        {
            const bool Ok = Lap.Count == 1 && LostContactFrames == 0 && bEdgeOk;
            UE_LOG(LogTemp, Display, TEXT("TOUR LAP %s time=%.3f s station=%.1f m maxError=%.3f m edgeExc=%+.3f m contactLoss=%d ticks=%d dtMs=%.4f..%.4f"),
                Ok ? TEXT("PASS") : TEXT("FAIL"), Lap.Last, Road.Along * .01, MaxDeviation * .01,
                (bHasEdgeExcursionSample ? MaxEdgeExcursionCm : 0.) * .01, LostContactFrames, Ticks, MinDt * 1000., MaxDt * 1000.);
            FPlatformMisc::RequestExitWithStatus(false, Ok ? 0 : 1);
        }
    }
    if (bTest && Time > 4.5f)
    {
        const bool bSilverstoneSmoke = bStraight || ActiveTrackId() == TourTrackRegistry::ETourCircuitId::SilverstoneGP;
        const double ExpectedZ = (IsValid(Circuit) && !bStraight)
            ? (Route.ElevationAt(Road.Along) + 50.0)
            : 50.;
        const bool bMovedForward = bSilverstoneSmoke
            ? (Position.X > 1000.)
            : (Road.Along > 1000. && Road.Along < Route.Length * 0.5);
        const bool Ok = Contacts == 4 && bMovedForward && Speed < 10. && FMath::Abs(Position.Z - ExpectedZ) < 5.;
        UE_LOG(LogTemp, Display, TEXT("TOUR SMOKE %s contacts=%d pos=%s speed=%.2f"), Ok ? TEXT("PASS") : TEXT("FAIL"), Contacts, *Position.ToString(), Speed);
        FPlatformMisc::RequestExitWithStatus(false, Ok ? 0 : 1);
    }
}
