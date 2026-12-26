#include "../TourMode.h"
#include "../Audio/TourAudioComponent.h"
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

    FVector ListenerPos, ListenerVelMps;
    FRotator ListenerRot;
    ComputeAudioListener(ListenerPos, ListenerRot, ListenerVelMps);
    const FVector DeltaM = (WorldLocation - ListenerPos) * .01;
    const double DistM = DeltaM.Size();
    if (!FMath::IsFinite(DistM) || DistM > 145.) return;

    const FVector CamRight = FRotationMatrix(ListenerRot).GetScaledAxis(EAxis::Y);
    const float Pan = float(FMath::Clamp((DeltaM | CamRight) / FMath::Max(DistM, 1.5), -1., 1.));

    TourSound::FImpactEvent Ev;
    Ev.Material = Material;
    Ev.Intensity = ClampedIntensity;
    Ev.Pan = Pan;
    Ev.DistanceM = float(DistM);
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
        const FRotationMatrix CamMat(CamRot);
        const FVector CamFwd = CamMat.GetScaledAxis(EAxis::X);
        const FVector CamRight = CamMat.GetScaledAxis(EAxis::Y);

        struct FRivalCandidate
        {
            int32 CarIndex = 0;
            const ATourDriver* Car = nullptr;
            double DistM = 0.;
            double ScoreDistM = 0.;
            FVector DeltaFocusM = FVector::ZeroVector;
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
            // Dual-Anchor Split Listener: anchor distance attenuation, candidate sorting, and
            // exhaust directivity at the ego car chassis center (FocusPos, 0% chase boom).
            const FVector DeltaFocusM = (CarPos - FocusPos) * .01;
            const double DistM = DeltaFocusM.Size();
            if (!FMath::IsFinite(DistM) || DistM > MaxRivalDistM) continue;
            const bool bWasActive = LastAudioRivalIndices.Contains(I);
            Candidates.Add({I, Car, DistM, bWasActive ? (DistM - HysteresisBonusM) : DistM, DeltaFocusM, CarPos});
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
            const FVector DirFocus = (C.DistM > 1.e-3) ? (C.DeltaFocusM / C.DistM) : CamFwd;

            // Smoothly blend pan origin from ego chassis (d < 15 m) to active camera (d > 30 m)
            // so door-to-door cars localize strongly while far-field glances stay screen-locked.
            const double PanBlend = FMath::SmoothStep(15., 30., C.DistM);
            const FVector PanOrigin = FMath::Lerp(FocusPos, CamPos, PanBlend);
            const FVector DeltaPanM = (C.CarPos - PanOrigin) * .01;
            const double DistPanM = DeltaPanM.Size();
            const FVector DirPan = (DistPanM > 1.e-3) ? (DeltaPanM / DistPanM) : CamFwd;

            // Keep Doppler line-of-sight on the active camera.
            const FVector DeltaCamM = (C.CarPos - CamPos) * .01;
            const double DistCamM = DeltaCamM.Size();
            const FVector DirCam = (DistCamM > 1.e-3) ? (DeltaCamM / DistCamM) : DirFocus;

            FVector RivalVelMps = Car->Chassis->GetPhysicsLinearVelocity() * .01;
            if (!FMath::IsFinite(RivalVelMps.X) || !FMath::IsFinite(RivalVelMps.Y) || !FMath::IsFinite(RivalVelMps.Z))
                RivalVelMps = FVector::ZeroVector;

            TourSound::FRivalFrame& Dst = Sound.RivalSlots[S];
            Dst = {};
            Dst.CarIndex = C.CarIndex;
            Dst.Profile = Src.Profile;
            Dst.DistanceM = float(C.DistM);
            Dst.Pan = float(FMath::Clamp((DeltaPanM | CamRight) / FMath::Max(DistPanM, 1.5), -1., 1.));
            Dst.FrontDot = float(FMath::Clamp(DirPan | CamFwd, -1., 1.));
            Dst.ExhaustDot = float(FMath::Clamp(DirFocus | Car->GetActorForwardVector(), -1., 1.));
            // Positive closing velocity (approaching) raises Doppler pitch; negative (receding) lowers it.
            Dst.RadialVelMps = float(FMath::Clamp(-((RivalVelMps - ListenerVelMps) | DirCam), -95., 95.));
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
