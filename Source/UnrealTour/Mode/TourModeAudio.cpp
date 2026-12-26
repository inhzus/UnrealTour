#include "../TourMode.h"
#include "../Audio/TourAudioComponent.h"
#include "../Audio/TourAudioSpatial.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "../Vehicle/TourCarBody.h"
#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"

void ATourDriver::InitDriveAudio()
{
    if (bPhoto || !GetWorld() || !GetWorld()->GetAudioDeviceRaw() || FParse::Param(FCommandLine::Get(), TEXT("NoTourAudio")))
        return;
    DriveSound = NewObject<UTourAudioComponent>(this);
    DriveSound->SetupAttachment(Chassis);
    DriveSound->RegisterComponent();
    DriveSound->Start();
}

void ATourDriver::BuildCarSoundFrame(TourSound::FFrame& Sound) const
{
    Sound.Profile = bGT3 ? TourSound::EVehicleProfile::GT3_V10 : TourSound::EVehicleProfile::EV_SU7Ultra;
    Sound.SpeedKph = Speed;
    Sound.Gear = Instruments.Gear;
    Sound.Rpm = Instruments.Rpm;
    Sound.RedlineRpm = Instruments.DisplayRedline;
    Sound.Throttle = ThrottleInput;
    Sound.ForwardG = Instruments.LongitudinalG;
    Sound.bPhysicsGearbox = bGT3;
    Sound.PhysicsShiftCut = bGT3 ? float(FMath::Clamp(1. - Powertrain.ShiftCut, 0., 1.)) : 0.f;
    Sound.PhysicsBlip = bGT3 ? float(Powertrain.ShiftBlip) : 0.f;
    Sound.bPhysicsLimiter = bGT3 && Powertrain.bLimiterActive;
    if (!bGT3)
    {
        const double MeanMotorRpm = (FMath::Abs(Powertrain.Rpm[0]) + FMath::Abs(Powertrain.Rpm[1]) + FMath::Abs(Powertrain.Rpm[2])) / 3.;
        if (IsStartHoldActive())
        {
            const float PrechargeRpm = (MeanMotorRpm > 1.0)
                ? float(MeanMotorRpm)
                : float(FMath::Clamp(ThrottleInput, 0.f, 1.f) * 12000.f);
            Sound.MotorRpm = PrechargeRpm;
            Sound.MotorLoad = float(FMath::Clamp(ThrottleInput * 0.78f, 0.f, 1.f));
            Sound.RegenLoad = 0.f;
        }
        else
        {
            Sound.MotorRpm = float(MeanMotorRpm);
            Sound.MotorLoad = float(FMath::Clamp(Powertrain.DriveW / TourUltra::FSpec::PeakW, 0., 1.));
            Sound.RegenLoad = float(FMath::Clamp(Powertrain.RegenW / TourUltra::FSpec::PeakRegenW, 0., 1.));
        }
    }

    // Read-only Physics Telemetry Bridge (Stage 1 foundation for Stage 2 Tire/Brake & Stage 3 Underbody/Scrape DSP).
    // Populates per-wheel tire, slip, MF6.2 3-zone/flash thermal, wetness, real surface flags,
    // per-wheel brake hydraulics/torque/disc-temp/ABS-valve, and FloorBottomingForceN without
    // modifying any physics state or Stage 1 sonic output.
    TourSound::FWheelTelemetry& WTel = Sound.Wheel;
    WTel = {};
    auto FiniteOr = [](double V, float Fallback) -> float
    {
        return FMath::IsFinite(V) ? float(V) : Fallback;
    };

    float MaxWetness = (TireState.bBrakePackage && TireState.BrakeControllerConfig.bWetMode) ? 1.f : 0.f;
    for (int32 I = 0; I < TourSound::NumWheels; ++I)
    {
        const TourUltra::FWheel& W = Powertrain.Wheel[I];
        if (ContactSim)
        {
            const TourUltra::FContact& P = ContactSim->Patches[I];
            WTel.LoadN[I] = FMath::Max(FiniteOr(P.LoadN, 0.f), 0.f);
            WTel.SlipAngleRad[I] = FiniteOr(P.SlipAngleRad, 0.f);
            WTel.KerbFraction[I] = FMath::Clamp(FiniteOr(P.KerbFraction, 0.f), 0.f, 1.f);
            WTel.GrassFraction[I] = FMath::Clamp(FiniteOr(P.GrassFraction, 0.f), 0.f, 1.f);
            WTel.OffTrackFraction[I] = FMath::Clamp(FiniteOr(P.OffTrackFraction, 0.f), 0.f, 1.f);
            WTel.HeightRangeM[I] = FMath::Max(FiniteOr(ContactSim->PatchInfo[I].HeightRangeM, 0.f), 0.f);
            const int32 ResolvedSurf = (P.SurfaceKind >= 0) ? P.SurfaceKind : (P.Asphalt ? 0 : 3);
            WTel.SurfaceKind[I] = int8(FMath::Clamp(ResolvedSurf, 0, 127));
            MaxWetness = FMath::Max(MaxWetness, FMath::Clamp(FiniteOr(P.Wetness, 0.f), 0.f, 1.f));
        }

        // Signed longitudinal slip ratio (prefer measured wheel slip when wheel dynamics are active).
        const double SignedSlip = TireState.bWheelDynamics ? W.WheelSlipMeasured : W.SlipRatio;
        WTel.SlipRatio[I] = FMath::Clamp(FiniteOr(SignedSlip, 0.f), -1.5f, 1.5f);
        WTel.bWheelLocked[I] = (W.bWheelLocked || W.bBrakeLocked) ? 1u : 0u;
        WTel.bWheelSpinning[I] = W.bWheelSpinning ? 1u : 0u;
        WTel.EffectiveAlphaPeakDeg[I] = FMath::Clamp(FiniteOr(W.EffectiveAlphaPeakDeg, 7.16f), 1.f, 25.f);

        // MF6.2 3-zone + flash + carcass thermal telemetry.
        WTel.TireTempInnerC[I] = FiniteOr(W.TireTempInnerC, 85.f);
        WTel.TireTempMidC[I] = FiniteOr(W.TireTempMidC, 85.f);
        WTel.TireTempOuterC[I] = FiniteOr(W.TireTempOuterC, 85.f);
        WTel.TireFlashTempC[I] = FiniteOr(W.TireFlashTempC, 85.f);
        WTel.TireCarcassTempC[I] = FiniteOr(W.CarcassC, 85.f);
        WTel.TireWear[I] = FMath::Clamp(FiniteOr(W.Wear, 0.f), 0.f, 1.f);

        // Per-wheel brake hydraulics, friction/regen torque, thermal & Bosch ABS valve state.
        WTel.BrakePressureBar[I] = FMath::Max(FiniteOr(W.BrakePressureBar, 0.f), 0.f);
        WTel.BrakeFrictionTorqueNm[I] = FMath::Max(FiniteOr(W.BrakeFrictionTorqueNm, 0.f), 0.f);
        WTel.BrakeRegenTorqueNm[I] = FMath::Max(FiniteOr(W.BrakeRegenTorqueNm, 0.f), 0.f);
        WTel.BrakeDiscTempC[I] = FiniteOr(FMath::Max(W.BrakeDiscSurfaceC, W.DiscTempC), 40.f);
        WTel.BrakePadTempC[I] = FiniteOr(W.BrakePadC, 40.f);
        WTel.BrakeAbsDuty[I] = FMath::Clamp(FiniteOr(W.BrakeAbsDuty, 0.f), 0.f, 1.f);
        WTel.BrakeAbsValveState[I] = uint8(FMath::Clamp(TireState.BrakeControllerState.Abs[I].ValveState, 0, 2));
    }

    WTel.Wetness = MaxWetness;
    WTel.FloorBottomingForceN = ContactSim ? FMath::Max(FiniteOr(ContactSim->Ledger.Floor.Z, 0.f), 0.f) : 0.f;
    WTel.AssistDriveCut = FMath::Clamp(FiniteOr(Powertrain.AssistDriveCut, 0.f), 0.f, 1.f);
    WTel.BrakePedal = FMath::Clamp(FiniteOr(Powertrain.BrakeEffectivePedal, BrakeInput), 0.f, 1.f);
    WTel.bBrakeAbsActive = Powertrain.bBrakeAbsActive;
    WTel.bAssistTcActive = Powertrain.bAssistTcActive;
    WTel.bValid = bUltra || ContactSim.IsValid();
}

void ATourDriver::ComputeAudioListener(FVector& OutPos, FRotator& OutRot, FVector& OutVelMps) const
{
    const ATourDriver* Focus = GetFocusedCar();
    if (!Focus)
    {
        OutPos = GetActorLocation();
        OutRot = GetActorRotation();
        OutVelMps = FVector::ZeroVector;
        return;
    }
    OutPos = Focus->GetActorLocation();
    OutRot = FRotator(0., Focus->GetActorRotation().Yaw, 0.);
    if (!bPhoto && !bInspect)
    {
        FVector Mount = Chase.Offset;
        if (Focus->Body && Chase.View == FTourChaseCamera::EView::Hood)
            Mount.Z += Focus->Body->RearSightlineLift() * FMath::SmoothStep(95., 155., FMath::Abs(Chase.Aim.Yaw));
        Mount *= Focus->Vehicle().CameraScale;
        Mount.Z += float(Settings.HeightOffsetCm);
        OutPos = Focus->GetActorLocation() + OutRot.RotateVector(Mount);
        OutRot = OutRot + Chase.Aim;
    }
    else if (Camera)
    {
        OutPos = Camera->GetComponentLocation();
        OutRot = Camera->GetComponentRotation();
    }
    OutVelMps = (Focus->Chassis) ? (Focus->Chassis->GetPhysicsLinearVelocity() * .01) : FVector::ZeroVector;
    if (!FMath::IsFinite(OutVelMps.X) || !FMath::IsFinite(OutVelMps.Y) || !FMath::IsFinite(OutVelMps.Z))
        OutVelMps = FVector::ZeroVector;
}

void ATourDriver::TriggerImpactAudio(const FVector& WorldLocation, TourSound::EImpactMaterial Material,
    float Intensity, float Scrape)
{
    if (!DriveSound || !FMath::IsFinite(Intensity) || !FMath::IsFinite(Scrape) ||
        !FMath::IsFinite(WorldLocation.X) || !FMath::IsFinite(WorldLocation.Y) || !FMath::IsFinite(WorldLocation.Z))
        return;
    const float ClampedIntensity = FMath::Clamp(Intensity, 0.f, 1.f);
    if (ClampedIntensity <= .02f) return;

    // Anti-flood cooldown across simultaneous multi-car contacts; allow stronger hits to cut through.
    if (Time - LastGlobalImpactAudioTime < .035 && ClampedIntensity <= LastGlobalImpactIntensity * 1.15f)
        return;

    const ATourDriver* Focus = GetFocusedCar();
    const FVector FocusPos = Focus ? Focus->GetActorLocation() : GetActorLocation();
    FVector ListenerPos, ListenerVelMps;
    FRotator ListenerRot;
    ComputeAudioListener(ListenerPos, ListenerRot, ListenerVelMps);

    // Unified Dual-Anchor Spatializer geometry shared cleanly with Rivals & Scrapes.
    const TourAudio::FDualAnchorGeometry Geom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
        WorldLocation, FVector::ZeroVector, FVector::ForwardVector,
        FocusPos, ListenerPos, ListenerRot, ListenerVelMps);
    if (!FMath::IsFinite(Geom.DistanceM) || Geom.DistanceM > TourAudio::FSpatializer::EventCullEndM)
        return;

    TourSound::FImpactEvent Ev;
    Ev.Material = Material;
    Ev.Intensity = ClampedIntensity;
    Ev.Pan = Geom.Pan;
    Ev.DistanceM = Geom.DistanceM;
    Ev.Scrape = FMath::Clamp(Scrape, 0.f, 1.f);
    DriveSound->TriggerImpact(Ev);
    LastGlobalImpactAudioTime = Time;
    LastGlobalImpactIntensity = ClampedIntensity;
}

void ATourDriver::PublishFocusedAudio()
{
    const ATourDriver* Focus = GetFocusedCar();
    if (!Focus) return;
    TourSound::FFrame Sound = Focus->LastSoundFrame;
    Sound.Hood = !bInspect && Chase.View == FTourChaseCamera::EView::Hood;
    Sound.Far = bInspect || Chase.View == FTourChaseCamera::EView::Far;
    Sound.NumRivals = 0;

    if (RaceCars.Num() > 1)
    {
        FVector CamPos, ListenerVelMps;
        FRotator CamRot;
        ComputeAudioListener(CamPos, CamRot, ListenerVelMps);
        const FVector FocusPos = Focus->GetActorLocation();

        struct FRivalCandidate
        {
            int32 CarIndex = 0;
            const ATourDriver* Car = nullptr;
            double DistM = 0.;
            double ScoreDistM = 0.;
            FVector CarPos = FVector::ZeroVector;
        };
        TArray<FRivalCandidate, TInlineAllocator<16>> Candidates;
        constexpr double MaxRivalDistM = 205.;
        constexpr double HysteresisBonusM = 4.;

        for (int32 I = 0; I < RaceCars.Num(); ++I)
        {
            const ATourDriver* Car = RaceCars[I].Get();
            if (!IsValid(Car) || Car == Focus || !Car->Chassis) continue;
            const FVector CarPos = Car->GetActorLocation();
            const double DistM = ((CarPos - FocusPos) * .01).Size();
            if (!FMath::IsFinite(DistM) || DistM > MaxRivalDistM) continue;
            const bool bWasActive = LastAudioRivalIndices.Contains(I);
            Candidates.Add({I, Car, DistM, bWasActive ? (DistM - HysteresisBonusM) : DistM, CarPos});
        }
        Candidates.Sort([](const FRivalCandidate& A, const FRivalCandidate& B)
        {
            return A.ScoreDistM < B.ScoreDistM;
        });

        LastAudioRivalIndices.Reset();
        const int32 Selected = FMath::Min(Candidates.Num(), TourSound::MaxRivals);
        Sound.NumRivals = uint8(Selected);
        for (int32 S = 0; S < Selected; ++S)
        {
            const FRivalCandidate& C = Candidates[S];
            LastAudioRivalIndices.Add(C.CarIndex);
            const ATourDriver* Car = C.Car;
            const TourSound::FFrame& Src = Car->LastSoundFrame;

            FVector RivalVelMps = Car->Chassis->GetPhysicsLinearVelocity() * .01;
            if (!FMath::IsFinite(RivalVelMps.X) || !FMath::IsFinite(RivalVelMps.Y) || !FMath::IsFinite(RivalVelMps.Z))
                RivalVelMps = FVector::ZeroVector;

            // Unified Dual-Anchor Spatializer geometry (15..30 m pan blend, ego distance, camera Doppler).
            const TourAudio::FDualAnchorGeometry Geom = TourAudio::FSpatializer::ComputeDualAnchorGeometry(
                C.CarPos, RivalVelMps, Car->GetActorForwardVector(),
                FocusPos, CamPos, CamRot, ListenerVelMps);

            TourSound::FRivalFrame& Dst = Sound.RivalSlots[S];
            Dst = {};
            Dst.CarIndex = C.CarIndex;
            Dst.Profile = Src.Profile;
            Dst.DistanceM = Geom.DistanceM;
            Dst.Pan = Geom.Pan;
            Dst.FrontDot = Geom.FrontDot;
            Dst.ExhaustDot = Geom.ExhaustDot;
            Dst.RadialVelMps = Geom.RadialVelMps;
            Dst.SpeedKph = Src.SpeedKph;
            Dst.Rpm = Src.Rpm;
            Dst.RedlineRpm = Src.RedlineRpm;
            Dst.Throttle = Src.Throttle;
            Dst.Gear = Src.Gear;
            Dst.bPhysicsGearbox = Src.bPhysicsGearbox;
            Dst.PhysicsShiftCut = Src.PhysicsShiftCut;
            Dst.PhysicsBlip = Src.PhysicsBlip;
            Dst.bPhysicsLimiter = Src.bPhysicsLimiter;
            Dst.MotorRpm = Src.MotorRpm;
            Dst.MotorLoad = Src.MotorLoad;
            Dst.RegenLoad = Src.RegenLoad;
            Dst.TireScrub = Src.Road.Scrub;
            Dst.Kerb = Src.Road.Kerb;
        }
    }

    LastAudioFocusCarIndex = FocusCarIndex;
    LastAudioRpm = Sound.Rpm;
    if (DriveSound) DriveSound->Publish(Sound);
}

void ATourDriver::OnStartSequenceEvent(const TourStart::FStartSequenceEvent& Event)
{
    if (!DriveSound) return;
    switch (Event.Kind)
    {
        case TourStart::EStartEventKind::RedLightLit:
            DriveSound->TriggerStartTone(TourSound::EStartToneKind::RedLightBeep, uint8(FMath::Clamp(Event.LightIndex, 0, 255)));
            break;
        case TourStart::EStartEventKind::LightsOutGo:
            DriveSound->TriggerStartTone(TourSound::EStartToneKind::LightsOutGo, 0);
            break;
        default:
            break;
    }
}
