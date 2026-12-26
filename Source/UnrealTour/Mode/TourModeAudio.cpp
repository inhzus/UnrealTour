#include "../TourMode.h"
#include "../Audio/TourAudioComponent.h"
#include "../Audio/TourAudioCollision.h"
#include "../Audio/TourAudioSpatial.h"
#include "../Track/CircuitVerge.h"
#include "../Track/TourCircuitSurvey.h"
#include "../Track/TourTrack.h"
#include "../Vehicle/Physics/TourBrakeHardware.h"
#include "../Vehicle/Physics/TourContactSim.h"
#include "../Vehicle/TourCarBody.h"
#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Engine/Texture2D.h"
#include "Engine/World.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "TextureResource.h"

namespace TourAudio
{
// Read-only cached 2-bit surface lookup extracted once per track from ATourTrack's
// 2048x2048 GroundMask distance-field texture (built from FVenueGroundMask / FSpaGroundMask).
// Distinguishes real paved asphalt runoffs (0), grass/verge (1), and gravel traps (2)
// without touching any track/physics code or doing per-frame texture locks.
struct FGroundMaskAudioSurfaceCache
{
    static constexpr uint8 SurfPaved  = 0u;
    static constexpr uint8 SurfGrass  = 1u;
    static constexpr uint8 SurfGravel = 2u;

    TWeakObjectPtr<const UTexture2D> SourceTex;
    int32 SizeX = 0;
    int32 SizeY = 0;
    double MinX = 0.0;
    double MinY = 0.0;
    double InvSpanX = 0.0;
    double InvSpanY = 0.0;
    TArray<uint8> Packed2Bit; // 4 texels per byte -> 1.0 MB at 2048x2048
    bool bValid = false;

    void RefreshForTrack(const ATourTrack* Track)
    {
        const UTexture2D* Tex = Track ? Track->GetGroundMaskTexture() : nullptr;
        if (!Tex)
        {
            if (bValid)
            {
                SourceTex.Reset();
                Packed2Bit.Reset();
                bValid = false;
            }
            return;
        }
        if (bValid && SourceTex.Get() == Tex)
            return;

        SourceTex = Tex;
        bValid = false;
        Packed2Bit.Reset();

        const FTexturePlatformData* PlatformData = Tex->GetPlatformData();
        if (!PlatformData || PlatformData->Mips.IsEmpty())
            return;

        const FTexture2DMipMap& Mip = PlatformData->Mips[0];
        const int32 W = Mip.SizeX;
        const int32 H = Mip.SizeY;
        const int64 ExpectedBytes = int64(W) * int64(H) * int64(sizeof(FColor));
        if (W <= 0 || H <= 0 || Mip.BulkData.GetBulkDataSize() < ExpectedBytes)
            return;

        const FColor* Pixels = static_cast<const FColor*>(Mip.BulkData.LockReadOnly());
        if (!Pixels)
            return;

        // Match exact bounds used when the track built GroundMaskTexture.
        if (Track->GetTrackId() == TourTrackRegistry::ETourCircuitId::SpaFrancorchamps)
        {
            const TSharedRef<const TourCircuit::FTourCircuitSurvey> Survey = Track->GetSurvey();
            constexpr double CellCm = 150.0;
            constexpr double PadCm = 16000.0;
            const double SpaMinX = FMath::FloorToDouble((Survey->BoundsCm.Min.X - PadCm) / CellCm) * CellCm;
            const double SpaMaxX = FMath::CeilToDouble((Survey->BoundsCm.Max.X + PadCm) / CellCm) * CellCm;
            const double SpaMinY = FMath::FloorToDouble((Survey->BoundsCm.Min.Y - PadCm) / CellCm) * CellCm;
            const double SpaMaxY = FMath::CeilToDouble((Survey->BoundsCm.Max.Y + PadCm) / CellCm) * CellCm;
            MinX = SpaMinX;
            MinY = SpaMinY;
            InvSpanX = 1.0 / FMath::Max(1.0, SpaMaxX - SpaMinX);
            InvSpanY = 1.0 / FMath::Max(1.0, SpaMaxY - SpaMinY);
        }
        else
        {
            const FLinearColor Bounds = TourCircuit::FVenueGroundMask::DistanceTextureBounds();
            MinX = double(Bounds.R);
            MinY = double(Bounds.G);
            InvSpanX = double(Bounds.B);
            InvSpanY = double(Bounds.A);
        }

        SizeX = W;
        SizeY = H;
        const int64 NumTexels = int64(W) * int64(H);
        Packed2Bit.SetNumZeroed(int32((NumTexels + 3) / 4));

        // Channel mapping from CreateDistanceTexture:
        //   R = DistBorder / 16m (0 on Road | FlagPaved | FlagGravel)
        //   B = DistGravel / 12m (0 on FlagGravel)
        //   A = DistGrass  / 32m (0 on Grass)
        for (int64 Idx = 0; Idx < NumTexels; ++Idx)
        {
            const FColor& C = Pixels[Idx];
            uint8 Code = SurfGrass;
            if (C.B <= 10u)
                Code = SurfGravel;
            else if (C.R <= 8u)
                Code = SurfPaved;
            Packed2Bit[int32(Idx >> 2)] |= uint8(Code << ((Idx & 3) * 2));
        }
        Mip.BulkData.Unlock();
        bValid = true;
    }

    bool SampleSurface(double WorldXCm, double WorldYCm, uint8& OutCode) const
    {
        if (!bValid || SizeX <= 0 || SizeY <= 0)
            return false;
        const double U = (WorldXCm - MinX) * InvSpanX;
        const double V = (WorldYCm - MinY) * InvSpanY;
        if (U < 0.0 || U > 1.0 || V < 0.0 || V > 1.0)
            return false;
        const int32 Tx = FMath::Clamp(FMath::FloorToInt(U * double(SizeX)), 0, SizeX - 1);
        const int32 Ty = FMath::Clamp(FMath::FloorToInt(V * double(SizeY)), 0, SizeY - 1);
        const int64 Idx = int64(Ty) * int64(SizeX) + int64(Tx);
        OutCode = (Packed2Bit[int32(Idx >> 2)] >> ((Idx & 3) * 2)) & 0x3u;
        return true;
    }
};

static FGroundMaskAudioSurfaceCache& GetGroundMaskAudioCache()
{
    static FGroundMaskAudioSurfaceCache Cache;
    return Cache;
}
}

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
    Sound.Profile = TourSound::ToAudioVehicleProfile(Vehicle().AudioProfile);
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

    // Read-only Physics & Real-Surface Telemetry Bridge (Stage 2 Tire/Brake & Stage 3 Underbody/Scrape DSP).
    // Populates per-wheel tire, slip, MF6.2 3-zone/flash thermal, wetness, real GroundMask/PatchInfo
    // surface classification (paved runoff vs grass vs gravel vs kerb), per-wheel brake hydraulics/torque/
    // disc-temp/ABS-valve, and FloorBottomingForceN without modifying any physics state.
    TourSound::FWheelTelemetry& WTel = Sound.Wheel;
    WTel = {};
    auto FiniteOr = [](double V, float Fallback) -> float
    {
        return FMath::IsFinite(V) ? float(V) : Fallback;
    };

    TourAudio::FGroundMaskAudioSurfaceCache& SurfaceCache = TourAudio::GetGroundMaskAudioCache();
    SurfaceCache.RefreshForTrack(Circuit.Get());

    const TourVehicleRegistry::FVehicleEntry& Veh = Vehicle();
    const float StaticTotalN = float(FMath::Max(Veh.MassKg, 800.0) * 9.81);
    const float StaticFrontShare = FMath::Clamp(float(Veh.StaticFrontShare), 0.30f, 0.70f);
    const float NominalFrontN = 0.5f * StaticTotalN * StaticFrontShare;
    const float NominalRearN  = 0.5f * StaticTotalN * (1.f - StaticFrontShare);

    const FVector CarPosCm = Chassis ? Chassis->GetComponentLocation() : GetActorLocation();
    const FQuat CarQuat = Chassis ? Chassis->GetComponentQuat() : GetActorQuat();

    if (IsValid(Circuit))
    {
        const double RibCm = Circuit->GetSurvey()->KerbStyle.RibPitchCm;
        if (FMath::IsFinite(RibCm) && RibCm > 10.0)
            WTel.KerbRibPitchM = FMath::Clamp(float(RibCm * 0.01), 0.25f, 1.50f);
    }

    const bool bWetMode = TireState.bBrakePackage && TireState.BrakeControllerConfig.bWetMode;
    WTel.CompoundKind = bWetMode ? 2u : (bGT3 ? 0u : 1u);

    if (TireState.bBrakePackage)
    {
        WTel.MaxBrakeTorqueNm[0] = FMath::Max(FiniteOr(
            TourBrakeHardware::FullPedalTorqueNm(TireState.BrakeControllerConfig.Hardware, true), 3800.f), 500.f);
        WTel.MaxBrakeTorqueNm[1] = FMath::Max(FiniteOr(
            TourBrakeHardware::FullPedalTorqueNm(TireState.BrakeControllerConfig.Hardware, false), 2100.f), 500.f);
    }
    else
    {
        WTel.MaxBrakeTorqueNm[0] = bGT3 ? 3800.f : 4500.f;
        WTel.MaxBrakeTorqueNm[1] = bGT3 ? 2100.f : 2400.f;
    }

    float MaxWetness = bWetMode ? 1.f : 0.f;
    float RealScrubSum = 0.f;
    float RealKerbSum = 0.f;

    for (int32 I = 0; I < TourSound::NumWheels; ++I)
    {
        const TourUltra::FWheel& W = Powertrain.Wheel[I];
        WTel.NominalLoadN[I] = (I < 2) ? NominalFrontN : NominalRearN;

        float WheelWet = bWetMode ? 1.f : 0.f;
        if (ContactSim)
        {
            const TourUltra::FContact& P = ContactSim->Patches[I];
            const TourContact::FContactPatchInfo& PatchInfo = ContactSim->PatchInfo[I];
            WTel.LoadN[I] = FMath::Max(FiniteOr(P.LoadN, 0.f), 0.f);
            WTel.SlipAngleRad[I] = FiniteOr(P.SlipAngleRad, 0.f);
            WTel.KerbFraction[I] = FMath::Clamp(FMath::Max(FiniteOr(P.KerbFraction, 0.f), FiniteOr(PatchInfo.KerbFraction, 0.f)), 0.f, 1.f);
            WTel.GrassFraction[I] = FMath::Clamp(FMath::Max(FiniteOr(P.GrassFraction, 0.f), FiniteOr(PatchInfo.GrassFraction, 0.f)), 0.f, 1.f);
            WTel.OffTrackFraction[I] = FMath::Clamp(FMath::Max(FiniteOr(P.OffTrackFraction, 0.f), FiniteOr(PatchInfo.OffTrackFraction, 0.f)), 0.f, 1.f);
            WTel.HeightRangeM[I] = FMath::Max(FiniteOr(PatchInfo.HeightRangeM, 0.f), 0.f);
            WheelWet = FMath::Max(WheelWet, FMath::Clamp(FiniteOr(P.Wetness, 0.f), 0.f, 1.f));
            WTel.WheelWetness[I] = WheelWet;
            MaxWetness = FMath::Max(MaxWetness, WheelWet);

            // Real surface polygon classification (replaces 207/320 cm BeyondEdge guesses):
            // Priority: 1) Physical kerb contact -> 2) GroundMask Gravel/PavedRunoff/Grass when off carriageway
            //           -> 3) Physics ContactSim SurfaceKind / Asphalt flag.
            int32 ResolvedSurf = (P.SurfaceKind >= 0) ? P.SurfaceKind : ((PatchInfo.SurfaceKind >= 0) ? PatchInfo.SurfaceKind : (P.Asphalt ? 0 : 3));
            const bool bOnKerb = (WTel.KerbFraction[I] >= 0.35f) || (ResolvedSurf == 2);
            const bool bBeyondRoadEdge = (ContactSim->Beyond[I] > 1.e-3) || !P.Asphalt || (ResolvedSurf == 3) || (ResolvedSurf == 4);

            if (!bOnKerb && bBeyondRoadEdge && SurfaceCache.bValid)
            {
                const FVector WheelLocalCm(Veh.AxleX(I) * 100.0, Veh.AxleY(I) * 100.0, 0.0);
                const FVector WheelWorldCm = CarPosCm + CarQuat.RotateVector(WheelLocalCm);
                uint8 MaskCode = TourAudio::FGroundMaskAudioSurfaceCache::SurfGrass;
                if (SurfaceCache.SampleSurface(WheelWorldCm.X, WheelWorldCm.Y, MaskCode))
                {
                    if (MaskCode == TourAudio::FGroundMaskAudioSurfaceCache::SurfGravel)
                    {
                        ResolvedSurf = 4; // TourTire::ESurface::Gravel
                        WTel.GravelFraction[I] = FMath::Clamp(1.f - WTel.KerbFraction[I], 0.f, 1.f);
                        WTel.GrassFraction[I] = 0.f;
                    }
                    else if (MaskCode == TourAudio::FGroundMaskAudioSurfaceCache::SurfPaved)
                    {
                        // Real paved asphalt runoff / pit lane -> plays asphalt, NEVER grass/gravel!
                        ResolvedSurf = (WheelWet > 0.1f) ? 1 : 0;
                        WTel.GravelFraction[I] = 0.f;
                        WTel.GrassFraction[I] = 0.f;
                    }
                    else
                    {
                        ResolvedSurf = 3; // TourTire::ESurface::Grass
                        WTel.GrassFraction[I] = FMath::Clamp(FMath::Max(WTel.GrassFraction[I], 1.f - WTel.KerbFraction[I]), 0.f, 1.f);
                        WTel.GravelFraction[I] = 0.f;
                    }
                }
            }
            else if (ResolvedSurf == 4)
            {
                WTel.GravelFraction[I] = FMath::Clamp(1.f - WTel.KerbFraction[I], 0.f, 1.f);
                WTel.GrassFraction[I] = 0.f;
            }
            else if (ResolvedSurf == 5)
            {
                // Paved asphalt runoff apron -> clean asphalt audio (never grass/gravel).
                ResolvedSurf = (WheelWet > 0.1f) ? 1 : 0;
                WTel.GravelFraction[I] = 0.f;
                WTel.GrassFraction[I] = 0.f;
            }
            else if (ResolvedSurf == 0 || ResolvedSurf == 1)
            {
                WTel.GravelFraction[I] = 0.f;
                if (WTel.OffTrackFraction[I] < 0.05f)
                    WTel.GrassFraction[I] = 0.f;
            }
            WTel.SurfaceKind[I] = int8(FMath::Clamp(ResolvedSurf, 0, 127));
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

        // Synchronize summary Road.Scrub / Road.Kerb for rival spatial slots from real telemetry.
        const float LoadW = 0.25f * FMath::Sqrt(FMath::Clamp(WTel.LoadN[I] / FMath::Max(WTel.NominalLoadN[I], 500.f), 0.f, 1.8f));
        const float HardW = FMath::Clamp(1.f - (WTel.GrassFraction[I] + WTel.GravelFraction[I]), 0.f, 1.f);
        const float AlphaN = FMath::RadiansToDegrees(FMath::Abs(WTel.SlipAngleRad[I])) / FMath::Max(WTel.EffectiveAlphaPeakDeg[I], 2.f);
        const float LatScrub = FMath::SmoothStep(0.55f, 1.20f, AlphaN);
        const float LockScrub = WTel.bWheelLocked[I] ? 1.f : FMath::SmoothStep(0.12f, 0.55f, FMath::Max(-WTel.SlipRatio[I], 0.f));
        const float SpinScrub = WTel.bWheelSpinning[I] ? 0.8f : FMath::SmoothStep(0.10f, 0.45f, FMath::Max(WTel.SlipRatio[I], 0.f));
        RealScrubSum += LoadW * HardW * FMath::Clamp(FMath::Max3(LatScrub, LockScrub, SpinScrub), 0.f, 1.f);
        RealKerbSum += LoadW * WTel.KerbFraction[I];
    }

    WTel.Wetness = MaxWetness;
    WTel.FloorBottomingForceN = ContactSim ? FMath::Max(FiniteOr(ContactSim->Ledger.Floor.Z, 0.f), 0.f) : 0.f;
    WTel.AssistDriveCut = FMath::Clamp(FiniteOr(Powertrain.AssistDriveCut, 0.f), 0.f, 1.f);
    WTel.BrakePedal = FMath::Clamp(FiniteOr(Powertrain.BrakeEffectivePedal, BrakeInput), 0.f, 1.f);
    WTel.bBrakeAbsActive = Powertrain.bBrakeAbsActive;
    WTel.bAssistTcActive = Powertrain.bAssistTcActive;
    WTel.bValid = bUltra || ContactSim.IsValid();

    // Wire continuous GT3/SU7 underbody floor-bottoming scrape directly from Ledger.Floor.Z (profile-aware).
    Sound.ScrapeContacts[static_cast<int32>(TourSound::EScrapeChannel::UnderbodyFloorSkid)] =
        TourAudio::ComputeFloorSkidState(WTel.FloorBottomingForceN, float(Speed), Sound.Profile);

    if (WTel.bValid)
    {
        Sound.Road.Scrub = RealScrubSum;
        Sound.Road.Kerb = RealKerbSum;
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
    if (Time - LastGlobalImpactAudioTime < .065 && ClampedIntensity <= LastGlobalImpactIntensity * 1.25f)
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
