#include "TourSound.h"
#include "TourAudioCollision.h"
#include "TourAudioPowertrainProfile.h"
#include "HAL/FileManager.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformTime.h"
#include "Misc/Paths.h"

namespace TourSound
{
using namespace TourAudio;

void FRoad::AddWheel(float LoadRatio, float SlipRad, float Brake, float BeyondEdgeCm, float KerbWeight, float SlipRatio)
{
    const float Weight = 0.25f * FMath::Sqrt(FMath::Clamp(LoadRatio, 0.f, 1.6f));
    const float Soft = FMath::SmoothStep(207.f, 260.f, BeyondEdgeCm);
    const float AbsSlip = FMath::Abs(SlipRad);
    const float Lateral = FMath::SmoothStep(0.035f, 0.16f, AbsSlip);
    // Use modeled longitudinal slip where available. Legacy only has brake demand.
    const float LongSlip = SlipRatio >= 0.f ? FMath::SmoothStep(0.055f, 0.10f, SlipRatio) : 0.f;
    const float Demand = SlipRatio >= 0.f ? 0.38f * LongSlip : 0.30f * FMath::SmoothStep(0.68f, 1.f, Brake);
    Contact += Weight;
    Turf += Weight * Soft;
    TurfSlip += Weight * Soft * FMath::SmoothStep(0.025f, 0.22f, AbsSlip);
    Loose += Weight * FMath::SmoothStep(320.f, 650.f, BeyondEdgeCm);
    Kerb += Weight * KerbWeight;
    Scrub += Weight * Unit(Lateral + Demand) * (1.f - Soft);
    BrakeLoad += Weight * Unit(Brake) * (1.f - Soft);
}

void FBand::Tune(float InRate, float Hz, float Q)
{
    const float SafeRate = FMath::Max(InRate, 8000.f);
    const float W = 2.f * UE_PI * FMath::Min(Hz / SafeRate, 0.45f);
    const float Alpha = FMath::Sin(W) / (2.f * Q);
    A = Alpha / (1.f + Alpha);
    B = 2.f * FMath::Cos(W) / (1.f + Alpha);
    C = (Alpha - 1.f) / (Alpha + 1.f);
}

FVoice::FVoice(float SampleRate)
    : Bank(FSampleBank::Get()),
      Rate(FMath::Max(SampleRate, 8000.f)),
      Dt(1.f / Rate)
{
    State.Master = 0.f;

    Mixer.Init(Rate);
    OneShotPool.Init(Rate);
    ScrapePool.Init(Rate, &Bank.Get());
    StartToneVoice.Init(Rate);
    // Prewarm static read-only 2048-tap partitioned modal IR spectra bank once off the audio thread.
    (void)TourAudio::FPartitionedIrBank::Get();

    // Offset initial loop phases slightly so layers never align mechanically.
    for (int32 I = 0; I < MaxRivals; ++I) RivalVoices[I].Reset();
}

void FVoice::ResetVoiceState(const FFrame& Target)
{
    const uint32 SavedImpactId = LastConsumedImpactId;
    const uint32 SavedPropImpactId = LastConsumedPropImpactId;
    const uint32 SavedStartToneId = LastConsumedStartToneId;

    State = {};
    State.ResetId = Target.ResetId;
    State.Profile = Target.Profile;
    State.Master = 0.f;
    State.RedlineRpm = Target.RedlineRpm;
    State.bPhysicsGearbox = Target.bPhysicsGearbox;
    State.bPhysicsLimiter = Target.bPhysicsLimiter;
    State.TurboBoost = Target.TurboBoost;
    State.Gear = Target.Gear;
    const float ResetMaxRpm = IsGt3IceProfile(State.Profile)
        ? FMath::Max(9000.f, GetEngineAudioProfile(State.Profile).MaxRpm)
        : 9000.f;
    State.Rpm = FMath::Clamp(FMath::IsFinite(Target.Rpm) ? Target.Rpm : 950.f, 950.f, ResetMaxRpm);
    State.SpeedKph = FMath::Clamp(FMath::IsFinite(Target.SpeedKph) ? Target.SpeedKph : 0.f, 0.f, 380.f);
    State.Throttle = Unit(FMath::IsFinite(Target.Throttle) ? Target.Throttle : 0.f);
    State.ForwardG = FMath::IsFinite(Target.ForwardG) ? Target.ForwardG : 0.f;
    State.MotorRpm = FMath::Clamp(FMath::IsFinite(Target.MotorRpm) ? Target.MotorRpm : 0.f, 0.f, 32000.f);
    State.MotorLoad = Unit(FMath::IsFinite(Target.MotorLoad) ? Target.MotorLoad : 0.f);
    State.RegenLoad = Unit(FMath::IsFinite(Target.RegenLoad) ? Target.RegenLoad : 0.f);
    State.Hood = Unit(Target.Hood);
    State.Far = Unit(Target.Far);
    State.Engine = Unit(Target.Engine);
    State.Wind = Unit(Target.Wind);
    State.Tires = Unit(Target.Tires);
    State.Brakes = Unit(FMath::IsFinite(Target.Brakes) ? Target.Brakes : 1.f);
    State.Ambience = Unit(FMath::IsFinite(Target.Ambience) ? Target.Ambience : 1.f);
    State.UnderpassReverbBoost = FMath::Clamp(
        FMath::IsFinite(Target.UnderpassReverbBoost) ? Target.UnderpassReverbBoost : 0.f,
        0.f, UnderpassReverbBoostMax);
    State.UnderpassAttackSec = (FMath::IsFinite(Target.UnderpassAttackSec) && Target.UnderpassAttackSec > 0.005f)
        ? FMath::Clamp(Target.UnderpassAttackSec, 0.005f, 1.0f) : UnderpassReverbEnvelopeSec;
    State.UnderpassReleaseSec = (FMath::IsFinite(Target.UnderpassReleaseSec) && Target.UnderpassReleaseSec > 0.005f)
        ? FMath::Clamp(Target.UnderpassReleaseSec, 0.005f, 1.0f) : UnderpassReverbEnvelopeSec;
    ActiveUnderpassReleaseSec = State.UnderpassReleaseSec;
    State.WallDistanceM = FMath::IsFinite(Target.WallDistanceM) ? FMath::Clamp(Target.WallDistanceM, 0.25f, 100.f) : 100.f;
    State.WallPan = FMath::IsFinite(Target.WallPan) ? FMath::Clamp(Target.WallPan, -1.f, 1.f) : 0.f;
    State.WallMaxDistM = FMath::IsFinite(Target.WallMaxDistM)
        ? FMath::Clamp(Target.WallMaxDistM, WallSlapbackMaxDistM, 12.0f) : WallSlapbackMaxDistM;
    State.WallReflScale = FMath::IsFinite(Target.WallReflScale)
        ? FMath::Clamp(Target.WallReflScale, 0.25f, 2.0f) : 1.f;
    State.SpatialZone = Target.SpatialZone;
    State.TvCameraCutId = Target.TvCameraCutId;
    LastTvCameraCutId = Target.TvCameraCutId;
    TvCutPhase = ETvCutPhase::Idle;
    TvCutTimerS = 0.f;
    TvCutGain = 1.f;
    State.Rivals = Unit(Target.Rivals);
    State.Impacts = Unit(Target.Impacts);
    State.StartLights = Unit(FMath::IsFinite(Target.StartLights) ? Target.StartLights : 0.f);
    State.VehicleLpfAlpha = Unit(FMath::IsFinite(Target.VehicleLpfAlpha) ? Target.VehicleLpfAlpha : 0.f);
    State.RainIntensity = Unit(FMath::IsFinite(Target.RainIntensity) ? Target.RainIntensity : 0.f);
    State.EgoRainOcclusion = Unit(FMath::IsFinite(Target.EgoRainOcclusion) ? Target.EgoRainOcclusion : 0.f);
    State.ListenerRainOcclusion = Unit(FMath::IsFinite(Target.ListenerRainOcclusion) ? Target.ListenerRainOcclusion : 0.f);
    State.TrackWetnessGlobal = Unit(FMath::IsFinite(Target.TrackWetnessGlobal) ? Target.TrackWetnessGlobal : 0.f);
    State.RainWindSpeedMps = FMath::Clamp(FMath::IsFinite(Target.RainWindSpeedMps) ? Target.RainWindSpeedMps : 0.f, 0.f, 30.f);
    State.ThunderEventId = Target.ThunderEventId;
    State.ThunderIntensity = Unit(FMath::IsFinite(Target.ThunderIntensity) ? Target.ThunderIntensity : 0.f);
    State.ThunderPan = FMath::Clamp(FMath::IsFinite(Target.ThunderPan) ? Target.ThunderPan : 0.f, -1.f, 1.f);
    State.bTvBroadcast = Target.bTvBroadcast;
    State.bPerWheelWetnessAuthoritative = Target.bPerWheelWetnessAuthoritative;
    State.EngineTorqueNorm = FMath::IsFinite(Target.EngineTorqueNorm) ? Target.EngineTorqueNorm : -1.f;
    State.SignedDrivelineTorqueNorm = FMath::IsFinite(Target.SignedDrivelineTorqueNorm)
        ? FMath::Clamp(Target.SignedDrivelineTorqueNorm, -1.f, 1.f) : 0.f;
    State.EngineThrottleActual = FMath::IsFinite(Target.EngineThrottleActual) ? Target.EngineThrottleActual : -1.f;
    State.ClutchEngagement = Unit(FMath::IsFinite(Target.ClutchEngagement) ? Target.ClutchEngagement : 1.f);
    State.ShaftRpm = FMath::IsFinite(Target.ShaftRpm) ? FMath::Max(Target.ShaftRpm, 0.f) : 0.f;
    State.RpmRatePerSec = FMath::IsFinite(Target.RpmRatePerSec)
        ? FMath::Clamp(Target.RpmRatePerSec, -18000.f, 18000.f) : 0.f;
    State.ShiftPhase = Target.ShiftPhase;
    State.ShiftPhaseProgress = Unit(FMath::IsFinite(Target.ShiftPhaseProgress) ? Target.ShiftPhaseProgress : 0.f);
    State.ShiftEventCounter = Target.ShiftEventCounter;
    State.bTcIgnitionCutPulse = Target.bTcIgnitionCutPulse;
    State.TcDriveCut = Unit(FMath::IsFinite(Target.TcDriveCut) ? Target.TcDriveCut : 0.f);
    State.BackfireEventId = Target.BackfireEventId;
    State.BackfireTriggerKind = Target.BackfireTriggerKind;
    State.BackfireIntensity = FMath::IsFinite(Target.BackfireIntensity) ? FMath::Max(Target.BackfireIntensity, 0.f) : 0.f;
    State.AeroDraft = Unit(FMath::IsFinite(Target.AeroDraft) ? Target.AeroDraft : 0.f);
    State.AeroYawRad = FMath::Clamp(FMath::IsFinite(Target.AeroYawRad) ? Target.AeroYawRad : 0.f, -1.2f, 1.2f);
    State.AeroRideHeightFrontM = FMath::Clamp(FMath::IsFinite(Target.AeroRideHeightFrontM) ? Target.AeroRideHeightFrontM : 0.10f, 0.f, 0.40f);
    State.LsdLockTorqueNorm = FMath::Clamp(FMath::IsFinite(Target.LsdLockTorqueNorm) ? Target.LsdLockTorqueNorm : 0.f, 0.f, 1.5f);
    State.DrivelineTwistRad = FMath::Clamp(FMath::IsFinite(Target.DrivelineTwistRad) ? Target.DrivelineTwistRad : 0.f, -0.6f, 0.6f);
    State.DrivelineTwistVelRadS = FMath::Clamp(FMath::IsFinite(Target.DrivelineTwistVelRadS) ? Target.DrivelineTwistVelRadS : 0.f, -35.f, 35.f);
    State.ExhaustHeat = FMath::IsFinite(Target.ExhaustHeat) ? FMath::Clamp(Target.ExhaustHeat, -1.f, 1.f) : -1.f;
    State.ChassisStiffnessNorm = FMath::IsFinite(Target.ChassisStiffnessNorm) ? FMath::Clamp(Target.ChassisStiffnessNorm, 0.f, 2.5f) : 0.f;
    State.DraftSprayExposure = Unit(FMath::IsFinite(Target.DraftSprayExposure) ? Target.DraftSprayExposure : 0.f);
    State.WindGustAlpha = Unit(FMath::IsFinite(Target.WindGustAlpha) ? Target.WindGustAlpha : 0.f);
    State.DamageFrontAero = Unit(FMath::IsFinite(Target.DamageFrontAero) ? Target.DamageFrontAero : 0.f);
    State.DamageRearAero = Unit(FMath::IsFinite(Target.DamageRearAero) ? Target.DamageRearAero : 0.f);
    for (int32 C = 0; C < NumWheels; ++C)
        State.DamageCornerSusp[C] = Unit(FMath::IsFinite(Target.DamageCornerSusp[C]) ? Target.DamageCornerSusp[C] : 0.f);
    State.RelativeAirSpeedMps = FMath::IsFinite(Target.RelativeAirSpeedMps) ? FMath::Clamp(Target.RelativeAirSpeedMps, -1.f, 140.f) : -1.f;
    State.AmbientCrosswindMps = FMath::IsFinite(Target.AmbientCrosswindMps) ? FMath::Clamp(Target.AmbientCrosswindMps, -40.f, 40.f) : 0.f;
    State.AirDensityRatio = FMath::IsFinite(Target.AirDensityRatio) ? FMath::Clamp(Target.AirDensityRatio, 0.70f, 1.25f) : 1.0f;
    State.LeftWallDistanceM = FMath::IsFinite(Target.LeftWallDistanceM) ? FMath::Clamp(Target.LeftWallDistanceM, -1.f, 100.f) : -1.f;
    State.RightWallDistanceM = FMath::IsFinite(Target.RightWallDistanceM) ? FMath::Clamp(Target.RightWallDistanceM, -1.f, 100.f) : -1.f;
    State.CameraYawRelRad = FMath::IsFinite(Target.CameraYawRelRad) ? FMath::Clamp(Target.CameraYawRelRad, -UE_PI, UE_PI) : 0.f;
    State.CameraDistM = FMath::IsFinite(Target.CameraDistM) ? FMath::Clamp(Target.CameraDistM, 0.f, 60.f) : 0.f;
    State.CircuitAcousticId = Target.CircuitAcousticId;
    State.bHasMultiZoneWeights = Target.bHasMultiZoneWeights;
    State.ZoneWallWeight = Unit(FMath::IsFinite(Target.ZoneWallWeight) ? Target.ZoneWallWeight : 0.f);
    State.ZoneGrandstandWeight = Unit(FMath::IsFinite(Target.ZoneGrandstandWeight) ? Target.ZoneGrandstandWeight : 0.f);
    State.ZoneForestWeight = Unit(FMath::IsFinite(Target.ZoneForestWeight) ? Target.ZoneForestWeight : 0.f);
    State.ZoneUnderpassWeight = Unit(FMath::IsFinite(Target.ZoneUnderpassWeight) ? Target.ZoneUnderpassWeight : 0.f);
    State.ZoneValleyWeight = Unit(FMath::IsFinite(Target.ZoneValleyWeight) ? Target.ZoneValleyWeight : 0.f);
    State.OverheadTrafficRumble = Unit(FMath::IsFinite(Target.OverheadTrafficRumble) ? Target.OverheadTrafficRumble : 0.f);
    State.GrandstandCrowdExcite = Unit(FMath::IsFinite(Target.GrandstandCrowdExcite) ? Target.GrandstandCrowdExcite : 0.f);
    State.DistantPackBed = Target.DistantPackBed;
    State.Road = Target.Road;

    EvLowPos = EvHighPos = EvRegenPos = EvTorquePos = 0.0;
    TireRollPos = TireScrubPos = TireSquealPos = KerbPos = GrassPos = GravelPos = WindPos = BrakePos = 0.0;
    TiresBrakes.Reset();

    ShiftTime = 0.f;
    Cut = Target.bPhysicsGearbox ? Unit(Target.PhysicsShiftCut) : 0.f;
    Blip = Target.bPhysicsGearbox ? Unit(Target.PhysicsBlip) : 0.f;
    Lift = 0.f;
    const FEngineAudioProfile& ResetProf = GetEngineAudioProfile(State.Profile);
    const float Rev = IsGt3IceProfile(State.Profile)
        ? Unit((State.Rpm - ResetProf.RevBaseRpm) / FMath::Max(ResetProf.RevSpanRpm, 1.f))
        : Unit((State.Rpm - 1200.f) / 7400.f);
    const float InitThr = (IsGt3IceProfile(State.Profile) && State.EngineThrottleActual >= 0.f)
        ? Unit(State.EngineThrottleActual) : State.Throttle;
    LoadSmooth = (State.Profile == EVehicleProfile::EV_SU7Ultra)
        ? State.MotorLoad
        : ((State.EngineTorqueNorm >= 0.f) ? Unit(State.EngineTorqueNorm) : Unit(InitThr * 0.90f + 0.78f * Blip));
    FastThrottle = InitThr;
    Overrun = (State.Profile == EVehicleProfile::EV_SU7Ultra) ? State.RegenLoad : Unit((Rev - 0.12f) * 1.9f) * Unit(1.f - 3.8f * InitThr);
    SignedDrvSmooth = State.SignedDrivelineTorqueNorm;
    ClutchSmooth = State.ClutchEngagement;
    RpmRateSmooth = State.RpmRatePerSec;
    SubFrameElapsedS = 0.f;
    TurboBoost = 0.f;
    PrevTurboBoost = 0.f;
    BoostDumpIntegral = 0.f;
    TurboFlutterCooldown = 0.f;
    RawTach = State.Rpm;
    RawThrottle = State.Throttle;
    RawCut = Cut;
    RawBlip = Blip;
    LimiterPhase = 0.f;
    LimiterCut = 0.f;
    LimiterHoldSec = 0.f;
    PopCooldown = 0.f;
    LashDebounceS = 0.f;
    DrivelineTorqueSign = (SignedDrvSmooth >= 0.12f) ? int8(1) : ((SignedDrvSmooth <= -0.08f) ? int8(-1) : int8(0));
    PrevShiftPhase = State.ShiftPhase;
    LastShiftEventCounter = State.ShiftEventCounter;
    LastConsumedBackfireEventId = State.BackfireEventId;
    LastConsumedBackfireKind = 0u;
    bHasWave0Telemetry = IsGt3IceProfile(State.Profile) &&
        (State.EngineTorqueNorm >= 0.f || State.EngineThrottleActual >= 0.f ||
         State.ShiftPhase != 0u || State.ShiftEventCounter != 0u || State.BackfireEventId != 0u);
    GustLp1 = GustLp2 = 0.f;
    WindAirLpL = WindAirLpR = 0.f;
    PackNormGainSmooth = 1.f;
    AeroDsp.Reset();
    bLimiterCutting = false;
    bCutEngaged = Cut > 0.48f || (State.ShiftPhase == uint8(EShiftPhase::UpshiftCut));
    bBlipEngaged = Blip > 0.35f || (State.ShiftPhase == uint8(EShiftPhase::DownshiftBlip));
    EgoDownshiftBlipTriggers = 0;
    RivalDownshiftBlipTriggers = 0;
    EgoUpshiftRelightTriggers = 0;
    EgoBackfireDetonationTriggers = 0;
    DrivelineLashTriggers = 0;
    MechTransientTriggers = 0;
    PowertrainDsp.Reset();
    RainDsp.Reset(State.ListenerRainOcclusion, State.EgoRainOcclusion);
    CircuitAmbDsp.Reset();

    Mixer.Reset();
    OneShotPool.Reset();
    ScrapePool.Reset();
    StartToneVoice.Reset();

    for (int32 I = 0; I < MaxRivals; ++I) RivalVoices[I].Reset();
    for (int32 I = 0; I < MaxHeroRivals; ++I) HeroWallSlap[I].Reset();
    DistantPackBed.Reset();
    Persp = ResolvePerspectiveWeights(State.CameraMode, State.Hood, State.Far, State.CameraDistM);
    LastConsumedImpactId = SavedImpactId;
    LastConsumedPropImpactId = SavedPropImpactId;
    LastConsumedStartToneId = SavedStartToneId;
}

int32 FVoice::GetActiveRivalCount() const
{
    int32 Count = 0;
    for (int32 I = 0; I < MaxRivals; ++I) if (RivalVoices[I].bActive) ++Count;
    return Count;
}

int32 FVoice::GetActiveHeroRivalCount() const
{
    int32 Count = 0;
    for (int32 I = 0; I < MaxRivals; ++I) if (RivalVoices[I].bActive && RivalVoices[I].bHeroTier) ++Count;
    return Count;
}

int32 FVoice::GetActiveImpactCount() const
{
    return OneShotPool.GetActiveCountForBus(EAudioBus::ImpactsAndScrapes);
}

float FVoice::GetRivalDoppler(int32 CarIndex) const
{
    for (int32 I = 0; I < MaxRivals; ++I)
    {
        if (RivalVoices[I].bActive && RivalVoices[I].CarIndex == CarIndex)
            return RivalVoices[I].Doppler;
    }
    return 1.f;
}

float FVoice::GetRivalOcclusion(int32 CarIndex) const
{
    for (int32 I = 0; I < MaxRivals; ++I)
    {
        if (RivalVoices[I].bActive && RivalVoices[I].CarIndex == CarIndex)
            return RivalVoices[I].Occlusion;
    }
    return 0.f;
}

float FVoice::GetReflectWet() const
{
    const float DryHood = 1.f - Unit(Persp.Enclosure);
    const float Base = (State.Profile == EVehicleProfile::EV_SU7Ultra)
        ? (DryHood * (0.07f + 0.45f * Unit(Persp.ExteriorDist)))
        : (DryHood * (0.08f + 0.48f * Unit(Persp.ExteriorDist)));
    const float Boost = FMath::Clamp(State.UnderpassReverbBoost, 0.f, UnderpassReverbBoostMax);
    return FMath::Clamp(Base + Boost, 0.f, 1.f);
}

void FVoice::TriggerEgoOneShot(ESampleGroup Group, float Pitch, float Gain, float Priority, bool bPreFilterEgoExhaust)
{
    const int32 GIdx = FMath::Clamp(static_cast<int32>(Group), 0, NumSampleGroups - 1);
    const FSample* Sample = Bank->PickGroupSample(Group, GroupCursors[GIdx]);
    if (!Sample) return;
    OneShotPool.TriggerWav(*Sample, EAudioBus::EgoPowertrain, Pitch, Gain, Priority, true,
        0.70710678f, 0.70710678f, 0.f, bPreFilterEgoExhaust);
}

void FVoice::TriggerMechTransient(uint8 Kind, float Gain)
{
    if (!IsGt3IceProfile(State.Profile) || !FMath::IsFinite(Gain) || Gain <= 0.005f) return;
    const PowertrainAcoustics::FMechTransientSpec Spec = PowertrainAcoustics::GetMechTransientSpec(Kind);
    FPowertrainDsp::FMechSlot& Slot = PowertrainDsp.MechSlots[PowertrainDsp.NextMechSlot];
    PowertrainDsp.NextMechSlot = (PowertrainDsp.NextMechSlot + 1) % FPowertrainDsp::MaxMechSlots;
    Slot = {};
    Slot.bActive = true;
    Slot.Kind = Kind;
    Slot.Time = 0.f;
    Slot.Gain = FMath::Clamp(Gain, 0.f, 1.5f);
    Slot.Duration = Spec.DurationSec;
    Slot.LowDecay = Spec.LowDecay;
    Slot.HighDecay = Spec.HighDecay;
    Slot.LowWeight = Spec.LowWeight;
    Slot.HighWeight = Spec.HighWeight;
    Slot.LowBp.Tune(Rate, Spec.LowHz, Spec.LowQ);
    Slot.HighBp.Tune(Rate, Spec.HighHz, Spec.HighQ);
    ++MechTransientTriggers;
}

void FVoice::IngestBackfireEvent(const FFrame& Target)
{
    if (!IsGt3IceProfile(State.Profile)) return;
    if (Target.BackfireEventId > LastConsumedBackfireEventId && Target.BackfireEventId != 0u)
    {
        LastConsumedBackfireEventId = Target.BackfireEventId;
        LastConsumedBackfireKind = Target.BackfireTriggerKind;
        const float BfInt = FMath::Clamp(
            (FMath::IsFinite(Target.BackfireIntensity) && Target.BackfireIntensity > 0.f) ? Target.BackfireIntensity : 0.85f,
            0.25f, 1.35f);
        // Audio 3.0 Wave 3.0B Pillar 6: Waveguide-native 4-state tailpipe detonation injected directly
        // into BankLine/TailLine (retires legacy ExhaustPop WAV stacking on Ego Option A backfires;
        // waveguide backfire tap drives AmbienceReverbBus wall/underpass reflections cleanly!).
        const PowertrainAcoustics::FBackfireKindSpec Spec = PowertrainAcoustics::GetBackfireKindSpec(Target.BackfireTriggerKind);
        const float Heat = (State.ExhaustHeat >= 0.f) ? Unit(State.ExhaustHeat) : 0.65f;
        const float HeatScale = (Target.BackfireTriggerKind == 3u) ? FMath::Lerp(0.84f, 1.16f, Heat) : 1.0f;
        PowertrainDsp.Waveguide.TriggerBackfire(Target.BackfireTriggerKind, BfInt * HeatScale * 1.12f, Heat);
        if (Spec.CrackleAddGain > 0.01f)
        {
            PowertrainDsp.Waveguide.TriggerThermalCrackle(Spec.CrackleAddGain * BfInt * HeatScale * 0.55f, Heat);
            PowertrainDsp.ThermalCrackleEnv = FMath::Max(PowertrainDsp.ThermalCrackleEnv, Spec.CrackleAddGain * BfInt * HeatScale * 0.35f);
            if (Spec.SubThumpMul > 0.9f)
                PowertrainDsp.ThermalCrackleSubEnv = FMath::Max(PowertrainDsp.ThermalCrackleSubEnv, 0.28f * Spec.SubThumpMul * BfInt * HeatScale);
        }
        ++EgoBackfireDetonationTriggers;
    }
}

void FVoice::SelectGear(const FFrame& Target)
{
    const int32 Next = Target.Gear;
    if (IsGt3IceProfile(State.Profile) && Next != State.Gear && Next > 0 && State.Gear > 0)
    {
        const FEngineAudioProfile& EngProf = GetEngineAudioProfile(State.Profile);
        ShiftTime = 0.135f;
        const bool bDown = Next < State.Gear;
        if (bDown)
        {
            // Gear-decrement reset ensures rapid 6->1 cascades never miss a downshift blip edge.
            bBlipEngaged = false;
        }
        if (!Target.bPhysicsGearbox)
        {
            Blip = bDown ? 1.f : 0.f;
            TriggerMechTransient(1u, 0.38f);
            if (bDown)
            {
                TriggerEgoOneShot(EngProf.DownshiftBlipGroup, 0.94f + 0.10f * Unit(State.Rpm / FMath::Max(State.RedlineRpm, 1000.f)), 0.48f, 0.78f, true);
                ++EgoDownshiftBlipTriggers;
            }
            else
            {
                TriggerEgoOneShot(EngProf.UpshiftBarkGroup, 0.95f + 0.12f * Unit(State.Throttle), 0.70f, 0.80f, true);
                ++EgoUpshiftRelightTriggers;
            }
        }
    }
    State.Gear = Next;
}

void FVoice::IngestImpactEvents(const FFrame& Target)
{
    const int32 Count = FMath::Clamp(int32(Target.NumImpacts), 0, MaxImpactEvents);
    for (int32 I = 0; I < Count; ++I)
    {
        const FImpactEvent& Ev = Target.ImpactEvents[I];
        if (Ev.EventId > LastConsumedImpactId && Ev.EventId != 0u)
        {
            LastConsumedImpactId = Ev.EventId;
            // Stage 3: Multi-variation WAV-layered + velocity-scaled sub-thump impact via Unified Dual-Anchor Spatializer.
            ESampleGroup Group = ESampleGroup::ImpactCarToCar;
            if (Ev.Material == EImpactMaterial::HardBarrier) Group = ESampleGroup::ImpactHardBarrier;
            else if (Ev.Material == EImpactMaterial::ConcreteWall) Group = ESampleGroup::ImpactConcreteWall;
            else if (Ev.Material == EImpactMaterial::TyreBarrier) Group = ESampleGroup::ImpactTyreBarrier;
            const FSample* OptionalWav = Bank->PickGroupSample(Group, GroupCursors[static_cast<int32>(Group)]);
            OneShotPool.TriggerImpact(Ev, State.Hood, State.Far, Rng, OptionalWav, 1.05f);
        }
    }
}

void FVoice::IngestPropImpactEvents(const FFrame& Target)
{
    const int32 Count = FMath::Clamp(int32(Target.NumPropImpacts), 0, MaxPropImpactEvents);
    for (int32 I = 0; I < Count; ++I)
    {
        const FPropImpactEvent& Ev = Target.PropImpactEvents[I];
        if (Ev.EventId > LastConsumedPropImpactId && Ev.EventId != 0u)
        {
            LastConsumedPropImpactId = Ev.EventId;
            const ESampleGroup Group = (Ev.Material == EPropMaterial::MarkerBoard)
                ? ESampleGroup::PropMarkerBoard
                : ESampleGroup::PropCone;
            const FSample* OptionalWav = Bank->PickGroupSample(Group, GroupCursors[static_cast<int32>(Group)]);
            OneShotPool.TriggerPropImpact(Ev, State.Hood, State.Far, Rng, OptionalWav);
        }
    }
}

void FVoice::IngestStartToneEvent(const FFrame& Target)
{
    const FStartToneEvent& Ev = Target.StartToneEvent;
    if (Ev.EventId > LastConsumedStartToneId && Ev.EventId != 0u)
    {
        LastConsumedStartToneId = Ev.EventId;
        StartToneVoice.Trigger(Ev);
    }
}

void FVoice::RenderSingleSubBlock(const FFrame& Target, int32 SubCount, float* OutStereo, bool bResetFadeOnly)
{
    namespace PA = PowertrainAcoustics;
    const float SubDt = Dt * float(SubCount);
    const float SubFast = ComputeRateEnvCoef(SubDt, PA::SubFastRateHz);
    const float SubSlow = ComputeRateEnvCoef(SubDt, PA::SubSlowRateHz);
    const float PrevMaster = State.Master;

    if (bResetFadeOnly)
    {
        State.Master *= FMath::Exp(-900.f * SubDt);
    }
    else
    {
        ShiftTime = FMath::Max(0.f, ShiftTime - SubDt);
        const bool bGt3Ice = IsGt3IceProfile(State.Profile);
        if (bGt3Ice)
        {
            const EShiftPhase TargetShiftPhase = static_cast<EShiftPhase>(Target.ShiftPhase);
            if (Target.bPhysicsGearbox)
            {
                const float TargetCutVal = (TargetShiftPhase == EShiftPhase::UpshiftCut)
                    ? 1.f : Unit(Target.PhysicsShiftCut);
                const float CutTau = (TargetCutVal >= Cut) ? PA::ShiftCutAttackTauSec : PA::ShiftCutReleaseTauSec;
                Cut += ComputeTauEnvCoef(SubDt, CutTau) * (TargetCutVal - Cut);

                const float TargetBlipVal = (TargetShiftPhase == EShiftPhase::DownshiftBlip)
                    ? FMath::Max(Unit(Target.PhysicsBlip), 0.85f) : Unit(Target.PhysicsBlip);
                const float BlipTau = (TargetBlipVal >= Blip) ? PA::ShiftBlipAttackTauSec : PA::ShiftBlipReleaseTauSec;
                Blip += ComputeTauEnvCoef(SubDt, BlipTau) * (TargetBlipVal - Blip);
            }
            else
            {
                Cut += SubFast * ((ShiftTime > 0.058f ? 1.f : 0.f) - Cut);
            }
        }
        else if (Target.bPhysicsGearbox)
        {
            Cut += SubFast * (Unit(Target.PhysicsShiftCut) - Cut);
            Blip += SubFast * (Unit(Target.PhysicsBlip) - Blip);
        }
        else
        {
            Cut = 0.f;
            Blip = 0.f;
        }

        const float Tach = FMath::IsFinite(Target.Rpm) ? Target.Rpm : 950.f;
        const float Speed = FMath::Clamp(FMath::IsFinite(Target.SpeedKph) ? Target.SpeedKph : 0.f, 0.f, 380.f);
        const float MaxRpmCap = bGt3Ice
            ? FMath::Max(9000.f, GetEngineAudioProfile(State.Profile).MaxRpm)
            : 9000.f;
        const float RpmTarget = FMath::Clamp(Target.bPhysicsGearbox ? Tach : (Tach + Blip * 480.f), 950.f, MaxRpmCap);
        RawTach = RpmTarget;

        if (bGt3Ice)
        {
            // Wave 1: Adaptive dual-rate RPM tracking (tau=8.5 ms normal climb + bounded RpmRatePerSec sub-frame
            // slope extrapolation; tau=3.8 ms inside UpshiftCut/DownshiftBlip windows for >90% drop in 36 ms!).
            const EShiftPhase CurPhase = static_cast<EShiftPhase>(Target.ShiftPhase);
            const bool bFastShiftWin = (CurPhase == EShiftPhase::UpshiftCut || CurPhase == EShiftPhase::DownshiftBlip)
                || (Target.bPhysicsGearbox && (Target.PhysicsShiftCut > 0.35f || Target.PhysicsBlip > 0.25f));
            const float RpmTau = bFastShiftWin ? PA::RpmShiftFastTauSec : PA::RpmNormalTrackTauSec;
            const float RpmCoef = ComputeTauEnvCoef(SubDt, RpmTau);
            const float SafeRpmRate = FMath::IsFinite(Target.RpmRatePerSec)
                ? FMath::Clamp(Target.RpmRatePerSec, -PA::RpmRateClampPerSec, PA::RpmRateClampPerSec) : 0.f;
            const float ExtrapDt = FMath::Min(SubFrameElapsedS, PA::RpmExtrapMaxSec);
            const float RpmPred = FMath::Clamp(RpmTarget + SafeRpmRate * ExtrapDt, 850.f, MaxRpmCap);
            State.Rpm += RpmCoef * (RpmPred - State.Rpm);
            SubFrameElapsedS += SubDt;

            // Mirror Wave 0 960 Hz telemetry contract fields into audio State (strictly GT3 ICE).
            State.EngineTorqueNorm = FMath::IsFinite(Target.EngineTorqueNorm) ? Target.EngineTorqueNorm : -1.f;
            State.SignedDrivelineTorqueNorm = FMath::IsFinite(Target.SignedDrivelineTorqueNorm)
                ? FMath::Clamp(Target.SignedDrivelineTorqueNorm, -1.f, 1.f) : 0.f;
            State.EngineThrottleActual = FMath::IsFinite(Target.EngineThrottleActual) ? Target.EngineThrottleActual : -1.f;
            State.ClutchEngagement = Unit(FMath::IsFinite(Target.ClutchEngagement) ? Target.ClutchEngagement : 1.f);
            State.ShaftRpm = FMath::IsFinite(Target.ShaftRpm) ? FMath::Max(Target.ShaftRpm, 0.f) : 0.f;
            State.RpmRatePerSec = SafeRpmRate;
            State.ShiftPhase = Target.ShiftPhase;
            State.ShiftPhaseProgress = Unit(FMath::IsFinite(Target.ShiftPhaseProgress) ? Target.ShiftPhaseProgress : 0.f);
            State.ShiftEventCounter = Target.ShiftEventCounter;
            State.bTcIgnitionCutPulse = Target.bTcIgnitionCutPulse;
            State.TcDriveCut = Unit(FMath::IsFinite(Target.TcDriveCut) ? Target.TcDriveCut : 0.f);
            State.BackfireEventId = Target.BackfireEventId;
            State.BackfireTriggerKind = Target.BackfireTriggerKind;
            State.BackfireIntensity = FMath::IsFinite(Target.BackfireIntensity) ? FMath::Max(Target.BackfireIntensity, 0.f) : 0.f;
        }
        else
        {
            // STRICT SU7 EV ISOLATION: untouched SubSlow tracking.
            State.Rpm += SubSlow * (RpmTarget - State.Rpm);
        }
        State.Throttle += SubSlow * (RawThrottle - State.Throttle);
        State.ForwardG += SubSlow * ((FMath::IsFinite(Target.ForwardG) ? Target.ForwardG : 0.f) - State.ForwardG);
        State.SpeedKph += SubSlow * (Speed - State.SpeedKph);
        State.MotorRpm += SubSlow * ((FMath::IsFinite(Target.MotorRpm) ? Target.MotorRpm : 0.f) - State.MotorRpm);
        State.MotorLoad += SubSlow * ((FMath::IsFinite(Target.MotorLoad) ? Target.MotorLoad : 0.f) - State.MotorLoad);
        State.RegenLoad += SubSlow * ((FMath::IsFinite(Target.RegenLoad) ? Target.RegenLoad : 0.f) - State.RegenLoad);
        State.Hood += SubSlow * (Unit(Target.Hood) - State.Hood);
        State.Far += SubSlow * (Unit(Target.Far) - State.Far);
        State.Engine += SubSlow * (Unit(Target.Engine) - State.Engine);
        State.Wind += SubSlow * (Unit(Target.Wind) - State.Wind);
        State.Tires += SubSlow * (Unit(Target.Tires) - State.Tires);
        State.Brakes += SubSlow * (Unit(FMath::IsFinite(Target.Brakes) ? Target.Brakes : 1.f) - State.Brakes);
        State.Ambience += SubSlow * (Unit(FMath::IsFinite(Target.Ambience) ? Target.Ambience : 1.f) - State.Ambience);
        const float TargetUnderpassBoost = FMath::Clamp(
            FMath::IsFinite(Target.UnderpassReverbBoost) ? Target.UnderpassReverbBoost : 0.f,
            0.f, UnderpassReverbBoostMax);
        const float TargetAtkSec = (FMath::IsFinite(Target.UnderpassAttackSec) && Target.UnderpassAttackSec > 0.005f)
            ? FMath::Clamp(Target.UnderpassAttackSec, 0.005f, 1.0f) : UnderpassReverbEnvelopeSec;
        const float TargetRelSec = (FMath::IsFinite(Target.UnderpassReleaseSec) && Target.UnderpassReleaseSec > 0.005f)
            ? FMath::Clamp(Target.UnderpassReleaseSec, 0.005f, 1.0f) : UnderpassReverbEnvelopeSec;
        if (TargetUnderpassBoost > 0.001f)
        {
            ActiveUnderpassReleaseSec = TargetRelSec;
        }
        else if (State.UnderpassReverbBoost < 1.e-4f)
        {
            ActiveUnderpassReleaseSec = UnderpassReverbEnvelopeSec;
        }
        const float EnvSec = (TargetUnderpassBoost >= State.UnderpassReverbBoost) ? TargetAtkSec : ActiveUnderpassReleaseSec;
        const float UnderpassCoef = ComputeTauEnvCoef(SubDt, EnvSec);
        State.UnderpassReverbBoost += UnderpassCoef * (TargetUnderpassBoost - State.UnderpassReverbBoost);
        State.WallDistanceM = FMath::IsFinite(Target.WallDistanceM) ? FMath::Clamp(Target.WallDistanceM, 0.25f, 100.f) : 100.f;
        const float TargetWallPan = FMath::IsFinite(Target.WallPan) ? FMath::Clamp(Target.WallPan, -1.f, 1.f) : 0.f;
        State.WallPan += SubSlow * (TargetWallPan - State.WallPan);
        State.WallMaxDistM = FMath::IsFinite(Target.WallMaxDistM)
            ? FMath::Clamp(Target.WallMaxDistM, WallSlapbackMaxDistM, 12.0f) : WallSlapbackMaxDistM;
        State.WallReflScale = FMath::IsFinite(Target.WallReflScale)
            ? FMath::Clamp(Target.WallReflScale, 0.25f, 2.0f) : 1.f;
        State.SpatialZone = Target.SpatialZone;
        State.Rivals += SubSlow * (Unit(Target.Rivals) - State.Rivals);
        State.Impacts += SubSlow * (Unit(Target.Impacts) - State.Impacts);
        const float TargetStartLights = Unit(FMath::IsFinite(Target.StartLights) ? Target.StartLights : 0.f);
        State.StartLights += SubSlow * (TargetStartLights - State.StartLights);
        const float TargetLpf = Unit(FMath::IsFinite(Target.VehicleLpfAlpha) ? Target.VehicleLpfAlpha : 0.f);
        State.VehicleLpfAlpha += SubSlow * (TargetLpf - State.VehicleLpfAlpha);
        State.Master += SubSlow * (Unit(Target.Master) - State.Master);

        State.Road.Contact += SubFast * (Target.Road.Contact - State.Road.Contact);
        State.Road.Scrub += SubFast * (Target.Road.Scrub - State.Road.Scrub);
        State.Road.Kerb += SubFast * (Target.Road.Kerb - State.Road.Kerb);
        State.Road.Turf += SubFast * (Target.Road.Turf - State.Road.Turf);
        State.Road.TurfSlip += SubFast * (Target.Road.TurfSlip - State.Road.TurfSlip);
        State.Road.Loose += SubFast * (Target.Road.Loose - State.Road.Loose);
        State.Road.BrakeLoad += SubFast * (Target.Road.BrakeLoad - State.Road.BrakeLoad);
        State.Wheel = Target.Wheel;

        const float TargetRainIn = Unit(FMath::IsFinite(Target.RainIntensity) ? Target.RainIntensity : 0.f);
        if (TargetRainIn <= 1e-4f && State.RainIntensity <= 1e-4f)
            State.RainIntensity = 0.f;
        else
            State.RainIntensity = TargetRainIn;
        if (TvCutPhase != ETvCutPhase::FadingOut)
        {
            State.EgoRainOcclusion = Unit(FMath::IsFinite(Target.EgoRainOcclusion) ? Target.EgoRainOcclusion : 0.f);
            State.ListenerRainOcclusion = Unit(FMath::IsFinite(Target.ListenerRainOcclusion) ? Target.ListenerRainOcclusion : 0.f);
        }
        State.TrackWetnessGlobal += SubSlow * (Unit(FMath::IsFinite(Target.TrackWetnessGlobal) ? Target.TrackWetnessGlobal : 0.f) - State.TrackWetnessGlobal);
        State.RainWindSpeedMps = FMath::Clamp(FMath::IsFinite(Target.RainWindSpeedMps) ? Target.RainWindSpeedMps : 0.f, 0.f, 30.f);
        State.ThunderEventId = Target.ThunderEventId;
        State.ThunderIntensity = Unit(FMath::IsFinite(Target.ThunderIntensity) ? Target.ThunderIntensity : 0.f);
        State.ThunderPan = FMath::Clamp(FMath::IsFinite(Target.ThunderPan) ? Target.ThunderPan : 0.f, -1.f, 1.f);
        State.bTvBroadcast = Target.bTvBroadcast;
        State.bPerWheelWetnessAuthoritative = Target.bPerWheelWetnessAuthoritative;
        State.AeroDraft = Unit(FMath::IsFinite(Target.AeroDraft) ? Target.AeroDraft : 0.f);
        State.AeroYawRad = FMath::Clamp(FMath::IsFinite(Target.AeroYawRad) ? Target.AeroYawRad : 0.f, -1.2f, 1.2f);
        State.AeroRideHeightFrontM = FMath::Clamp(FMath::IsFinite(Target.AeroRideHeightFrontM) ? Target.AeroRideHeightFrontM : 0.10f, 0.f, 0.40f);
        State.LsdLockTorqueNorm = FMath::Clamp(FMath::IsFinite(Target.LsdLockTorqueNorm) ? Target.LsdLockTorqueNorm : 0.f, 0.f, 1.5f);
        State.DrivelineTwistRad = FMath::Clamp(FMath::IsFinite(Target.DrivelineTwistRad) ? Target.DrivelineTwistRad : 0.f, -0.6f, 0.6f);
        State.DrivelineTwistVelRadS = FMath::Clamp(FMath::IsFinite(Target.DrivelineTwistVelRadS) ? Target.DrivelineTwistVelRadS : 0.f, -35.f, 35.f);
        State.ExhaustHeat = FMath::IsFinite(Target.ExhaustHeat) ? FMath::Clamp(Target.ExhaustHeat, -1.f, 1.f) : -1.f;
        State.ChassisStiffnessNorm = FMath::IsFinite(Target.ChassisStiffnessNorm) ? FMath::Clamp(Target.ChassisStiffnessNorm, 0.f, 2.5f) : 0.f;
        State.DraftSprayExposure = Unit(FMath::IsFinite(Target.DraftSprayExposure) ? Target.DraftSprayExposure : 0.f);
        State.WindGustAlpha = Unit(FMath::IsFinite(Target.WindGustAlpha) ? Target.WindGustAlpha : 0.f);
        State.DamageFrontAero = Unit(FMath::IsFinite(Target.DamageFrontAero) ? Target.DamageFrontAero : 0.f);
        State.DamageRearAero = Unit(FMath::IsFinite(Target.DamageRearAero) ? Target.DamageRearAero : 0.f);
        for (int32 C = 0; C < NumWheels; ++C)
            State.DamageCornerSusp[C] = Unit(FMath::IsFinite(Target.DamageCornerSusp[C]) ? Target.DamageCornerSusp[C] : 0.f);
        State.RelativeAirSpeedMps = FMath::IsFinite(Target.RelativeAirSpeedMps) ? FMath::Clamp(Target.RelativeAirSpeedMps, -1.f, 140.f) : -1.f;
        State.AmbientCrosswindMps = FMath::IsFinite(Target.AmbientCrosswindMps) ? FMath::Clamp(Target.AmbientCrosswindMps, -40.f, 40.f) : 0.f;
        State.AirDensityRatio = FMath::IsFinite(Target.AirDensityRatio) ? FMath::Clamp(Target.AirDensityRatio, 0.70f, 1.25f) : 1.0f;
        State.LeftWallDistanceM = FMath::IsFinite(Target.LeftWallDistanceM) ? FMath::Clamp(Target.LeftWallDistanceM, -1.f, 100.f) : -1.f;
        State.RightWallDistanceM = FMath::IsFinite(Target.RightWallDistanceM) ? FMath::Clamp(Target.RightWallDistanceM, -1.f, 100.f) : -1.f;
        const float TargetCamYaw = FMath::IsFinite(Target.CameraYawRelRad) ? FMath::Clamp(Target.CameraYawRelRad, -UE_PI, UE_PI) : 0.f;
        float YawDelta = TargetCamYaw - State.CameraYawRelRad;
        if (YawDelta > UE_PI) YawDelta -= 2.f * UE_PI;
        else if (YawDelta < -UE_PI) YawDelta += 2.f * UE_PI;
        State.CameraYawRelRad += SubFast * YawDelta;
        if (State.CameraYawRelRad > UE_PI) State.CameraYawRelRad -= 2.f * UE_PI;
        else if (State.CameraYawRelRad < -UE_PI) State.CameraYawRelRad += 2.f * UE_PI;
        const float TargetCamDist = FMath::IsFinite(Target.CameraDistM) ? FMath::Clamp(Target.CameraDistM, 0.f, 60.f) : 0.f;
        State.CameraDistM += SubSlow * (TargetCamDist - State.CameraDistM);
        State.CircuitAcousticId = Target.CircuitAcousticId;
        State.bHasMultiZoneWeights = Target.bHasMultiZoneWeights;
        State.ZoneWallWeight += SubSlow * (Unit(FMath::IsFinite(Target.ZoneWallWeight) ? Target.ZoneWallWeight : 0.f) - State.ZoneWallWeight);
        State.ZoneGrandstandWeight += SubSlow * (Unit(FMath::IsFinite(Target.ZoneGrandstandWeight) ? Target.ZoneGrandstandWeight : 0.f) - State.ZoneGrandstandWeight);
        State.ZoneForestWeight += SubSlow * (Unit(FMath::IsFinite(Target.ZoneForestWeight) ? Target.ZoneForestWeight : 0.f) - State.ZoneForestWeight);
        State.ZoneUnderpassWeight += SubFast * (Unit(FMath::IsFinite(Target.ZoneUnderpassWeight) ? Target.ZoneUnderpassWeight : 0.f) - State.ZoneUnderpassWeight);
        State.ZoneValleyWeight += SubSlow * (Unit(FMath::IsFinite(Target.ZoneValleyWeight) ? Target.ZoneValleyWeight : 0.f) - State.ZoneValleyWeight);
        State.OverheadTrafficRumble += SubFast * (Unit(FMath::IsFinite(Target.OverheadTrafficRumble) ? Target.OverheadTrafficRumble : 0.f) - State.OverheadTrafficRumble);
        State.GrandstandCrowdExcite += SubSlow * (Unit(FMath::IsFinite(Target.GrandstandCrowdExcite) ? Target.GrandstandCrowdExcite : 0.f) - State.GrandstandCrowdExcite);
        State.DistantPackBed = Target.DistantPackBed;
        State.CameraMode = Target.CameraMode;
        State.AudioOutputMode = Target.AudioOutputMode;
        State.AudioDynamicRange = Target.AudioDynamicRange;

        const FAudioPerspectiveWeights TargetPersp = ResolvePerspectiveWeights(
            State.CameraMode, State.Hood, State.Far, State.CameraDistM);
        if (State.CameraMode == EAudioCameraMode::Legacy)
        {
            Persp = TargetPersp;
        }
        else
        {
            Persp.Enclosure           += SubSlow * (TargetPersp.Enclosure           - Persp.Enclosure);
            Persp.StructureConduction += SubSlow * (TargetPersp.StructureConduction - Persp.StructureConduction);
            Persp.RoadProximity       += SubSlow * (TargetPersp.RoadProximity       - Persp.RoadProximity);
            Persp.IntakeBalance       += SubSlow * (TargetPersp.IntakeBalance       - Persp.IntakeBalance);
            Persp.ExhaustRearAtten    += SubSlow * (TargetPersp.ExhaustRearAtten    - Persp.ExhaustRearAtten);
            Persp.ExteriorDist        += SubSlow * (TargetPersp.ExteriorDist        - Persp.ExteriorDist);
            Persp.OpenWindExposure    += SubSlow * (TargetPersp.OpenWindExposure    - Persp.OpenWindExposure);
            Persp.CabinWindBoom       += SubSlow * (TargetPersp.CabinWindBoom       - Persp.CabinWindBoom);
            Persp.CabinRain           += SubSlow * (TargetPersp.CabinRain           - Persp.CabinRain);
        }
    }

    Mixer.BeginSubBlock(SubCount);
    Mixer.ConfigureFromState(State, Target.BusMuteMask, Target.BusSoloMask, Target.BusTrim, &Persp);

    // 1) Ego Powertrain (GT3 V10 or SU7 Ultra EV) -> EgoPowertrain bus + ReverbSend.
    RenderEgoPowertrainSubBlock(SubCount);

    // 2) Rival Powertrain (4 Hero + 3 Mid-Field via Unified Dual-Anchor Spatializer) -> RivalPowertrain + ReverbSend.
    //    Advance frame-rate-independent TV hard-cut state machine (12 ms C1 fade-out -> zero-crossing snap -> 12 ms C1 fade-in).
    float TvCutStartGain = TvCutGain;
    float TvCutEndGain = TvCutGain;
    bool bTriggerTvZeroSnap = false;
    if (!bResetFadeOnly && TvCutPhase != ETvCutPhase::Idle)
    {
        TvCutTimerS += SubDt;
        if (TvCutPhase == ETvCutPhase::FadingOut)
        {
            if (TvCutTimerS >= TvHardCutFadeSec)
            {
                TvCutEndGain = 0.f;
                TvCutGain = 0.f;
                bTriggerTvZeroSnap = true;
            }
            else
            {
                const float U = FMath::Clamp(TvCutTimerS / TvHardCutFadeSec, 0.f, 1.f);
                TvCutEndGain = 0.5f * (1.f + FMath::Cos(UE_PI * U));
                TvCutGain = TvCutEndGain;
            }
        }
        else if (TvCutPhase == ETvCutPhase::FadingIn)
        {
            if (TvCutTimerS >= TvHardCutFadeSec)
            {
                TvCutEndGain = 1.f;
                TvCutGain = 1.f;
                TvCutPhase = ETvCutPhase::Idle;
                TvCutTimerS = 0.f;
            }
            else
            {
                const float U = FMath::Clamp(TvCutTimerS / TvHardCutFadeSec, 0.f, 1.f);
                TvCutEndGain = 0.5f * (1.f - FMath::Cos(UE_PI * U));
                TvCutGain = TvCutEndGain;
            }
        }
    }

    const bool bScaleTvAmb = (Target.bTvBroadcast != 0u)
        || (State.Engine < 0.001f)
        || (Target.BusTrim[static_cast<int32>(EAudioBus::EgoPowertrain)] < 0.001f);

    const bool bHasDistantBed = (State.DistantPackBed.CarCount > 0u && State.DistantPackBed.Energy > 0.005f)
        || (DistantPackBed.Env > 1e-4f);
    if (Target.NumRivals > 0 || GetActiveRivalCount() > 0 || bHasDistantBed)
    {
        if (Target.NumRivals > 0 || GetActiveRivalCount() > 0)
            RenderRivalSubBlock(SubCount);
        if (bHasDistantBed)
            RenderDistantPackBedSubBlock(SubCount);
        if (TvCutStartGain < 0.9999f || TvCutEndGain < 0.9999f)
        {
            FAudioBusStrip& RivalBus = Mixer.Bus(EAudioBus::RivalPowertrain);
            float* FarL = Mixer.GetFarRivalBufL();
            float* FarR = Mixer.GetFarRivalBufR();
            float* RevBufL = Mixer.GetReverbSendBufferL();
            float* RevBufR = Mixer.GetReverbSendBufferR();
            const float InvN = 1.f / float(FMath::Max(SubCount, 1));
            const float GainStep = (TvCutEndGain - TvCutStartGain) * InvN;
            float G = TvCutStartGain;
            for (int32 I = 0; I < SubCount; ++I)
            {
                G += GainStep;
                RivalBus.BufL[I] *= G;
                RivalBus.BufR[I] *= G;
                FarL[I] *= G;
                FarR[I] *= G;
                if (bScaleTvAmb)
                {
                    RevBufL[I] *= G;
                    RevBufR[I] *= G;
                }
            }
        }
    }

    // 2b) Procedural Dynamic Rain Bed & Hood/Cockpit Cabin Drops -> AmbienceReverbBus (exact 0 bypass when dry).
    //     Rendered before TV zero-crossing snap so outgoing rain fades to exact 0.0 prior to occlusion snap.
    RenderRainAmbienceSubBlock(SubCount, TvCutStartGain, TvCutEndGain, bScaleTvAmb);
    // 2c) Audio 4.0 Wave 4.0C: Compact 4-circuit stereo venue ambience WAV stem -> AmbienceReverbBus
    //     (exact 0 bypass on Generic; dynamically modulated by CircuitAcousticId, speed/pack, weather & Enclosure).
    RenderCircuitAmbienceStemSubBlock(SubCount, TvCutStartGain, TvCutEndGain, bScaleTvAmb);

    if (bTriggerTvZeroSnap)
    {
        TvCutPhase = ETvCutPhase::FadingIn;
        TvCutTimerS = 0.f;
        State.EgoRainOcclusion = Unit(FMath::IsFinite(Target.EgoRainOcclusion) ? Target.EgoRainOcclusion : 0.f);
        State.ListenerRainOcclusion = Unit(FMath::IsFinite(Target.ListenerRainOcclusion) ? Target.ListenerRainOcclusion : 0.f);
        RainDsp.SnapForTvCut(Target);
        UpdateRivalSlots(Target);
        for (int32 V = 0; V < MaxRivals; ++V)
        {
            FRivalVoice& RV = RivalVoices[V];
            if (!RV.bActive) continue;
            if (RV.bReleasing)
                RV.Reset();
            else
                RV.SnapForTvCut(RV.LastTarget);
        }
    }

    // 3) Tires & Surface + Brakes & Assists -> TiresAndSurface & BrakesAndAssists buses.
    RenderTiresAndBrakesSubBlock(SubCount);
    {
        float EffWetForReverb = State.TrackWetnessGlobal;
        if (State.Wheel.bValid)
        {
            const float WheelWetMean = 0.25f * (
                Unit(FMath::IsFinite(State.Wheel.WheelWetness[0]) ? State.Wheel.WheelWetness[0] : 0.f) +
                Unit(FMath::IsFinite(State.Wheel.WheelWetness[1]) ? State.Wheel.WheelWetness[1] : 0.f) +
                Unit(FMath::IsFinite(State.Wheel.WheelWetness[2]) ? State.Wheel.WheelWetness[2] : 0.f) +
                Unit(FMath::IsFinite(State.Wheel.WheelWetness[3]) ? State.Wheel.WheelWetness[3] : 0.f));
            EffWetForReverb = FMath::Max(EffWetForReverb,
                (State.bPerWheelWetnessAuthoritative != 0u)
                    ? WheelWetMean
                    : FMath::Max(WheelWetMean, Unit(FMath::IsFinite(State.Wheel.Wetness) ? State.Wheel.Wetness : 0.f)));
        }
        const float TireReverbScale = FMath::Lerp(0.65f, 0.90f, Unit(EffWetForReverb));
        const float UnderpassTireSend = (State.UnderpassReverbBoost > 1.e-5f)
            ? FMath::Clamp(State.UnderpassReverbBoost * TireReverbScale, 0.f, UnderpassReverbBoostMax)
            : 0.f;

        // Audio 1.1: Route tires cleanly into multi-zone AmbienceReverbBus near walls, grandstands, and bridges
        // (strictly 0.0 in open track so legacy open dry/wet tests remain bit-identical).
        const float HoodAtten = FMath::Lerp(1.0f, 0.62f, Unit(Persp.Enclosure));
        float ZoneTireSend = 0.f;
        if (State.WallDistanceM < State.WallMaxDistM)
        {
            const float Prox = Unit(1.f - State.WallDistanceM / FMath::Max(State.WallMaxDistM, 1.f));
            ZoneTireSend = FMath::Max(ZoneTireSend, Prox * 0.40f * State.WallReflScale * HoodAtten);
        }
        if (State.bHasMultiZoneWeights != 0u)
        {
            ZoneTireSend = FMath::Max(ZoneTireSend, State.ZoneGrandstandWeight * 0.36f * HoodAtten);
            ZoneTireSend = FMath::Max(ZoneTireSend, State.ZoneWallWeight * 0.28f * HoodAtten);
            ZoneTireSend = FMath::Max(ZoneTireSend, State.ZoneUnderpassWeight * 0.62f * FMath::Lerp(0.80f, 1.0f, Unit(EffWetForReverb)));
        }
        else if (State.SpatialZone == ESpatialZoneKind::Grandstand)
        {
            ZoneTireSend = FMath::Max(ZoneTireSend, 0.36f * HoodAtten);
        }
        else if (State.SpatialZone == ESpatialZoneKind::ConcreteWall || State.SpatialZone == ESpatialZoneKind::ArmcoBarrier)
        {
            ZoneTireSend = FMath::Max(ZoneTireSend, 0.28f * HoodAtten);
        }
        else if (State.SpatialZone == ESpatialZoneKind::UnderpassBridge)
        {
            ZoneTireSend = FMath::Max(ZoneTireSend, 0.62f * FMath::Lerp(0.80f, 1.0f, Unit(EffWetForReverb)));
        }

        Mixer.Bus(EAudioBus::TiresAndSurface).ReverbSend =
            FMath::Clamp(FMath::Max(UnderpassTireSend, ZoneTireSend), 0.f, 0.62f);
    }

    // 4) Aero Wind -> AeroWind bus.
    RenderAeroWindSubBlock(SubCount);

    // Audio 3.0 Wave 3.0B Pillar 4: Rotate Tires, Brakes, and Aero Crosswind stereo soundstages coherently
    // with continuous CameraYawRelRad (0-cost bypassed when |CameraYawRelRad| <= 0.04 rad or TV broadcast).
    if (State.bTvBroadcast == 0u && FMath::Abs(State.CameraYawRelRad) > 0.04f)
    {
        FAudioBusStrip& TireBus  = Mixer.Bus(EAudioBus::TiresAndSurface);
        FAudioBusStrip& BrakeBus = Mixer.Bus(EAudioBus::BrakesAndAssists);
        FAudioBusStrip& WindBus  = Mixer.Bus(EAudioBus::AeroWind);
        TourAudio::RotateStereoByCameraYaw(TireBus.BufL,  TireBus.BufR,  SubCount, State.CameraYawRelRad);
        TourAudio::RotateStereoByCameraYaw(BrakeBus.BufL, BrakeBus.BufR, SubCount, State.CameraYawRelRad);
        TourAudio::RotateStereoByCameraYaw(WindBus.BufL,  WindBus.BufR,  SubCount, State.CameraYawRelRad);
    }

    // 5) 12-Voice Hybrid One-Shot Pool (ego shift/overrun pops + collision/prop impacts) & 4-Channel Scrapes.
    if (OneShotPool.GetActiveCount() > 0)
    {
        const float ImpactBusFader = Mixer.Bus(EAudioBus::ImpactsAndScrapes).Fader;
        OneShotPool.RenderSubBlock(Mixer, SubCount, Persp.Enclosure, ImpactBusFader, Rng);
    }

    // Apply Far-view attenuation uniformly to the complete EgoPowertrain bus (engine + gearbox + ego one-shots).
    {
        const float FarRoll = 1.f - 0.18f * Unit(Persp.ExteriorDist);
        const float EgoFarScale = FarRoll * (1.f - 0.22f * Unit(Persp.ExteriorDist));
        if (FMath::Abs(EgoFarScale - 1.f) > 1e-5f)
        {
            FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
            for (int32 I = 0; I < SubCount; ++I)
            {
                EgoBus.BufL[I] *= EgoFarScale;
                EgoBus.BufR[I] *= EgoFarScale;
            }
        }
    }

    // 4-Channel Continuous Contact Scrape Pool -> ImpactsAndScrapes + ReverbSend.
    // Audio 1.2 Pillar 4: Consolidate FloorSkid calculation through single-source TourAudio::ComputeFloorSkidState
    // (deletes duplicate inline OnsetN=650/1800 pow(Norm, 0.68) implementation).
    FScrapeContactState EffectiveScrapes[MaxScrapeChannels];
    for (int32 C = 0; C < MaxScrapeChannels; ++C) EffectiveScrapes[C] = Target.ScrapeContacts[C];
    {
        constexpr int32 FloorIdx = static_cast<int32>(EScrapeChannel::UnderbodyFloorSkid);
        if (!EffectiveScrapes[FloorIdx].bActive && Target.Wheel.bValid)
        {
            EffectiveScrapes[FloorIdx] = TourAudio::ComputeFloorSkidState(
                Target.Wheel.FloorBottomingForceN, State.SpeedKph, State.Profile, State.DamageFrontAero);
        }
    }
    ScrapePool.RenderSubBlock(EffectiveScrapes, Persp.StructureConduction, Persp.ExteriorDist,
        Mixer.Bus(EAudioBus::ImpactsAndScrapes).Fader, Mixer, SubCount, Rng);

    // 6) FIA Standing-Start Cues -> UIAndRaceSignals (summed POST-vehicle-limiter).
    if (StartToneVoice.IsActive())
    {
        StartToneVoice.RenderSubBlock(Mixer, SubCount);
    }

    // 7) Mix all 8 buses -> AmbienceReverbBus -> 220 Hz Mud-Carve -> Warm LPF -> Master Limiter -> UI Sum -> SoftCeil.
    Mixer.MixSubBlock(SubCount, PrevMaster, State.Master, OutStereo, State.VehicleLpfAlpha);
}

void FVoice::Render(const FFrame& Target, float* Stereo, int32 Frames)
{
    if (!Stereo || Frames <= 0) return;
    const double StartSec = FPlatformTime::Seconds();

    int32 Offset = 0;

    // Fade briefly before clearing state on reset (or vehicle profile swap).
    if (State.ResetId != Target.ResetId || State.Profile != Target.Profile)
    {
        while (Offset < Frames && State.Master > 0.001f)
        {
            const int32 SubCount = FMath::Min(SubBlockMax, Frames - Offset);
            RenderSingleSubBlock(Target, SubCount, Stereo + Offset * 2, true);
            Offset += SubCount;
        }
        if (Offset >= Frames)
        {
            const double ElapsedUs = (FPlatformTime::Seconds() - StartSec) * 1e6;
            Meters.LastBlockCpuUs = float(ElapsedUs);
            return;
        }
        ResetVoiceState(Target);
    }

    State.RedlineRpm = Target.RedlineRpm;
    State.bPhysicsGearbox = Target.bPhysicsGearbox;
    State.bPhysicsLimiter = Target.bPhysicsLimiter;
    State.TurboBoost = Target.TurboBoost;
    SubFrameElapsedS = 0.f;
    if (IsGt3IceProfile(State.Profile))
    {
        if (Target.EngineTorqueNorm >= 0.f || Target.EngineThrottleActual >= 0.f ||
            Target.ShiftPhase != 0u || Target.ShiftEventCounter != 0u || Target.BackfireEventId != 0u)
        {
            bHasWave0Telemetry = true;
        }
    }
    SelectGear(Target);
    if (IsGt3IceProfile(State.Profile) && State.Throttle > 0.5f && Target.Throttle < 0.12f)
    {
        // Wave 1 / Item 419 Option A: remove unconditional 100% lift-off ExhaustPop;
        // retain Lift accent for internal manifold overrun burble, while external detonations
        // are driven 1:1 by Target.BackfireEventId via IngestBackfireEvent.
        Lift = 1.f;
    }
    IngestBackfireEvent(Target);
    if (Target.TvCameraCutId != LastTvCameraCutId)
    {
        LastTvCameraCutId = Target.TvCameraCutId;
        if (TvCutPhase == ETvCutPhase::Idle)
        {
            TvCutPhase = ETvCutPhase::FadingOut;
            TvCutTimerS = 0.f;
        }
        else if (TvCutPhase == ETvCutPhase::FadingIn)
        {
            TvCutPhase = ETvCutPhase::FadingOut;
            const float InvU = FMath::Acos(FMath::Clamp(2.f * TvCutGain - 1.f, -1.f, 1.f)) / UE_PI;
            TvCutTimerS = InvU * TvHardCutFadeSec;
        }
    }

    if (TvCutPhase != ETvCutPhase::FadingOut)
    {
        UpdateRivalSlots(Target);
    }
    IngestImpactEvents(Target);
    IngestPropImpactEvents(Target);
    IngestStartToneEvent(Target);

    RawThrottle = Unit(FMath::IsFinite(Target.Throttle) ? Target.Throttle : 0.f);
    RawCut = Target.bPhysicsGearbox ? Unit(FMath::IsFinite(Target.PhysicsShiftCut) ? Target.PhysicsShiftCut : 0.f) : 0.f;
    RawBlip = Target.bPhysicsGearbox ? Unit(FMath::IsFinite(Target.PhysicsBlip) ? Target.PhysicsBlip : 0.f) : 0.f;

    while (Offset < Frames)
    {
        const int32 SubCount = FMath::Min(SubBlockMax, Frames - Offset);
        RenderSingleSubBlock(Target, SubCount, Stereo + Offset * 2, false);
        Offset += SubCount;
    }

    // Update lock-free metering & CPU cost snapshot.
    const double ElapsedSec = FPlatformTime::Seconds() - StartSec;
    const float ElapsedUs = float(ElapsedSec * 1e6);
    TotalRenderSec += ElapsedSec;
    ++Meters.RenderedBlocks;
    Meters.RenderedFrames += uint64(Frames);
    Meters.LastBlockCpuUs = ElapsedUs;
    Meters.AvgBlockCpuUs = float((TotalRenderSec / double(FMath::Max<uint64>(Meters.RenderedBlocks, 1u))) * 1e6);
    Meters.PeakBlockCpuUs = FMath::Max(Meters.PeakBlockCpuUs, ElapsedUs);
    Meters.OneShotTriggers = OneShotPool.GetTriggerCount();
    Meters.OneShotSteals = OneShotPool.GetStealCount();
    Meters.OneShotDrops = OneShotPool.GetDropCount();
    Meters.ActiveOneShots = OneShotPool.GetActiveCount();
    Meters.ActiveScrapes = ScrapePool.GetActiveCount();
    Meters.ActiveRivals = GetActiveRivalCount();
    Meters.ActiveHeroRivals = GetActiveHeroRivalCount();
    Mixer.PopulateMeters(Meters);
}

namespace
{
FORCEINLINE float ReadCachedGainCvar(IConsoleVariable* Var, float Fallback)
{
    return Var ? FMath::Clamp(Var->GetFloat(), 0.f, 1.f) : Fallback;
}

void WriteWavHeaderBytes(uint8 (&Hdr)[44], int32 InSampleRate, int32 InNumChannels, uint32 DataBytes)
{
    auto PutU16 = [&](int32 Offset, uint16 Val)
    {
        Hdr[Offset + 0] = uint8(Val & 0xFFu);
        Hdr[Offset + 1] = uint8((Val >> 8) & 0xFFu);
    };
    auto PutU32 = [&](int32 Offset, uint32 Val)
    {
        Hdr[Offset + 0] = uint8(Val & 0xFFu);
        Hdr[Offset + 1] = uint8((Val >> 8) & 0xFFu);
        Hdr[Offset + 2] = uint8((Val >> 16) & 0xFFu);
        Hdr[Offset + 3] = uint8((Val >> 24) & 0xFFu);
    };

    const uint16 BitsPerSample = 16u;
    const uint16 BlockAlign = uint16(InNumChannels * (BitsPerSample / 8u));
    const uint32 ByteRate = uint32(InSampleRate) * uint32(BlockAlign);
    const uint32 RiffSize = 36u + DataBytes;

    Hdr[0] = 'R'; Hdr[1] = 'I'; Hdr[2] = 'F'; Hdr[3] = 'F';
    PutU32(4, RiffSize);
    Hdr[8] = 'W'; Hdr[9] = 'A'; Hdr[10] = 'V'; Hdr[11] = 'E';
    Hdr[12] = 'f'; Hdr[13] = 'm'; Hdr[14] = 't'; Hdr[15] = ' ';
    PutU32(16, 16u);
    PutU16(20, 1u); // PCM
    PutU16(22, uint16(InNumChannels));
    PutU32(24, uint32(InSampleRate));
    PutU32(28, ByteRate);
    PutU16(32, BlockAlign);
    PutU16(34, BitsPerSample);
    Hdr[36] = 'd'; Hdr[37] = 'a'; Hdr[38] = 't'; Hdr[39] = 'a';
    PutU32(40, DataBytes);
}
}

FOfflineWavCapturer::~FOfflineWavCapturer()
{
    Close();
}

bool FOfflineWavCapturer::Open(const FString& InWavPath, int32 InSampleRate)
{
    Close();
    if (InWavPath.IsEmpty()) return false;

    const FString Dir = FPaths::GetPath(InWavPath);
    if (!Dir.IsEmpty())
    {
        IFileManager::Get().MakeDirectory(*Dir, true);
    }

    TUniquePtr<FArchive> Writer(IFileManager::Get().CreateFileWriter(*InWavPath));
    if (!Writer)
    {
        return false;
    }

    SampleRate = FMath::Clamp(InSampleRate, 8000, 192000);
    WavPath = InWavPath;
    SampleAccumulator = 0.0;
    TotalAudioFrames = 0;
    CapturedVideoFrames = 0;
    SumSquares = 0.0;
    PeakAbs = 0.f;
    StagedFrame = {};
    bHasStagedFrame = false;
    ResetId = 0;
    NextImpactSlot = 0;
    RecentImpactCount = 0;
    NextImpactEventId = 0;
    NextPropImpactSlot = 0;
    RecentPropImpactCount = 0;
    NextPropImpactEventId = 0;
    LastStartToneEvent = {};
    NextStartToneEventId = 0;
    ClearScrapeContacts();

    uint8 InitialHeader[44] = {};
    WriteWavHeaderBytes(InitialHeader, SampleRate, NumChannels, 0u);
    Writer->Serialize(InitialHeader, sizeof(InitialHeader));
    if (Writer->IsError())
    {
        Writer->Close();
        return false;
    }

    Voice = MakeUnique<FVoice>(float(SampleRate));
    File = MoveTemp(Writer);
    return true;
}

void FOfflineWavCapturer::ResetDrive()
{
    ++ResetId;
    LastStartToneEvent = {};
    ClearScrapeContacts();
}

void FOfflineWavCapturer::TriggerImpact(FImpactEvent Event)
{
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) ||
        !FMath::IsFinite(Event.DistanceM) || !FMath::IsFinite(Event.Scrape))
        return;
    Event.Intensity = FMath::Clamp(Event.Intensity, 0.f, 1.f);
    Event.Pan = FMath::Clamp(Event.Pan, -1.f, 1.f);
    Event.DistanceM = FMath::Max(Event.DistanceM, 0.f);
    Event.Scrape = FMath::Clamp(Event.Scrape, 0.f, 1.f);
    Event.VehicleMassKg = (FMath::IsFinite(Event.VehicleMassKg) && Event.VehicleMassKg > 0.f)
        ? FMath::Clamp(Event.VehicleMassKg, 500.f, 5000.f) : 0.f;
    if (Event.Intensity <= 0.01f) return;
    Event.EventId = ++NextImpactEventId;
    RecentImpacts[NextImpactSlot] = Event;
    NextImpactSlot = (NextImpactSlot + 1) % MaxImpactEvents;
    RecentImpactCount = FMath::Min(RecentImpactCount + 1, MaxImpactEvents);
}

void FOfflineWavCapturer::TriggerPropImpact(FPropImpactEvent Event)
{
    if (!FMath::IsFinite(Event.Intensity) || !FMath::IsFinite(Event.Pan) || !FMath::IsFinite(Event.DistanceM))
        return;
    Event.Intensity = FMath::Clamp(Event.Intensity, 0.f, 1.f);
    Event.Pan = FMath::Clamp(Event.Pan, -1.f, 1.f);
    Event.DistanceM = FMath::Max(Event.DistanceM, 0.f);
    if (Event.Intensity <= 0.01f) return;
    Event.EventId = ++NextPropImpactEventId;
    RecentPropImpacts[NextPropImpactSlot] = Event;
    NextPropImpactSlot = (NextPropImpactSlot + 1) % MaxPropImpactEvents;
    RecentPropImpactCount = FMath::Min(RecentPropImpactCount + 1, MaxPropImpactEvents);
}

void FOfflineWavCapturer::ReportScrapeContact(EScrapeChannel Channel, EImpactMaterial Material,
    float Intensity, float SpeedMps, float Pan, float DistanceM, double NowSec)
{
    const int32 Idx = static_cast<int32>(Channel);
    if (Idx < 0 || Idx >= MaxScrapeChannels) return;
    if (!FMath::IsFinite(Intensity) || !FMath::IsFinite(SpeedMps) || !FMath::IsFinite(Pan) || !FMath::IsFinite(DistanceM))
        return;
    const float ClampedIntensity = FMath::Clamp(Intensity, 0.f, 1.f);
    const float ClampedSpeed = FMath::Clamp(SpeedMps, 0.f, 110.f);
    if (ClampedIntensity <= 0.01f || ClampedSpeed <= 0.5f) return;

    FScrapeLatch& L = ScrapeLatches[Idx];
    L.State.Material = Material;
    L.State.Intensity = ClampedIntensity;
    L.State.SpeedMps = ClampedSpeed;
    L.State.Pan = FMath::Clamp(Pan, -1.f, 1.f);
    L.State.DistanceM = FMath::Max(DistanceM, 0.5f);
    L.State.bActive = true;
    L.LastUpdateSec = NowSec;
}

bool FOfflineWavCapturer::IsScrapeChannelFresh(EScrapeChannel Channel, double NowSec, double WindowSec) const
{
    const int32 Idx = static_cast<int32>(Channel);
    if (Idx < 0 || Idx >= MaxScrapeChannels) return false;
    const FScrapeLatch& L = ScrapeLatches[Idx];
    return L.State.bActive && (NowSec - L.LastUpdateSec) <= WindowSec && (NowSec >= L.LastUpdateSec - 0.05);
}

void FOfflineWavCapturer::ClearScrapeContacts()
{
    for (int32 C = 0; C < MaxScrapeChannels; ++C)
    {
        ScrapeLatches[C] = {};
    }
}

void FOfflineWavCapturer::TriggerStartTone(EStartToneKind Kind, uint8 LightIndex, float Gain)
{
    if (Kind == EStartToneKind::None || !FMath::IsFinite(Gain))
        return;
    const float ClampedGain = FMath::Clamp(Gain, 0.f, 1.f);
    if (ClampedGain <= 0.001f)
        return;
    LastStartToneEvent.EventId = ++NextStartToneEventId;
    LastStartToneEvent.Kind = Kind;
    LastStartToneEvent.LightIndex = LightIndex;
    LastStartToneEvent.Gain = ClampedGain;
}

void FOfflineWavCapturer::StageFrame(const FFrame& InFrame, double NowSec, bool bApplyConsoleGains)
{
    FFrame Frame = InFrame;
    Frame.ResetId = ResetId;
    if (bApplyConsoleGains)
    {
        static IConsoleVariable* const CvarMaster      = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Master"));
        static IConsoleVariable* const CvarEngine      = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Engine"));
        static IConsoleVariable* const CvarWind        = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Wind"));
        static IConsoleVariable* const CvarTires       = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Tires"));
        static IConsoleVariable* const CvarBrakes      = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Brakes"));
        static IConsoleVariable* const CvarAmbience    = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Ambience"));
        static IConsoleVariable* const CvarRivals      = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Rivals"));
        static IConsoleVariable* const CvarImpacts     = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Impacts"));
        static IConsoleVariable* const CvarStartLights = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.StartLights"));
        static IConsoleVariable* const CvarRain        = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.Rain"));
        static IConsoleVariable* const CvarOutputMode  = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.OutputMode"));
        static IConsoleVariable* const CvarDynRange    = IConsoleManager::Get().FindConsoleVariable(TEXT("tour.Audio.DynamicRange"));

        Frame.Master      = ReadCachedGainCvar(CvarMaster, 1.f);
        Frame.Engine      = ReadCachedGainCvar(CvarEngine, 1.f);
        Frame.Wind        = ReadCachedGainCvar(CvarWind, 1.f);
        Frame.Tires       = ReadCachedGainCvar(CvarTires, 1.f);
        Frame.Brakes      = ReadCachedGainCvar(CvarBrakes, 1.f);
        Frame.Ambience    = ReadCachedGainCvar(CvarAmbience, 1.f);
        Frame.Rivals      = ReadCachedGainCvar(CvarRivals, 1.f);
        Frame.Impacts     = ReadCachedGainCvar(CvarImpacts, 0.90f);
        Frame.StartLights = ReadCachedGainCvar(CvarStartLights, 0.85f);
        const float RainCvar = ReadCachedGainCvar(CvarRain, 1.f);
        Frame.RainIntensity = FMath::Clamp(Frame.RainIntensity * RainCvar, 0.f, 1.f);
        if (CvarOutputMode) Frame.AudioOutputMode = uint8(FMath::Clamp(CvarOutputMode->GetInt(), 0, 1));
        if (CvarDynRange)   Frame.AudioDynamicRange = uint8(FMath::Clamp(CvarDynRange->GetInt(), 0, 2));
    }

    Frame.NumImpacts = uint8(RecentImpactCount);
    for (int32 I = 0; I < RecentImpactCount; ++I)
    {
        const int32 Idx = (NextImpactSlot - RecentImpactCount + I + MaxImpactEvents) % MaxImpactEvents;
        Frame.ImpactEvents[I] = RecentImpacts[Idx];
    }
    Frame.NumPropImpacts = uint8(RecentPropImpactCount);
    for (int32 I = 0; I < RecentPropImpactCount; ++I)
    {
        const int32 Idx = (NextPropImpactSlot - RecentPropImpactCount + I + MaxPropImpactEvents) % MaxPropImpactEvents;
        Frame.PropImpactEvents[I] = RecentPropImpacts[Idx];
    }
    Frame.StartToneEvent = LastStartToneEvent;

    constexpr double ScrapeHoldSec = 0.11;
    for (int32 C = 0; C < MaxScrapeChannels; ++C)
    {
        if (!Frame.ScrapeContacts[C].bActive)
        {
            const FScrapeLatch& L = ScrapeLatches[C];
            if (L.State.bActive && (NowSec - L.LastUpdateSec) <= ScrapeHoldSec && (NowSec >= L.LastUpdateSec - 0.05))
            {
                Frame.ScrapeContacts[C] = L.State;
            }
        }
    }

    StagedFrame = Frame;
    bHasStagedFrame = true;
}

int32 FOfflineWavCapturer::CaptureVideoFrame(double DtSeconds)
{
    if (!IsOpen() || !FMath::IsFinite(DtSeconds) || DtSeconds <= 0.0)
    {
        return 0;
    }

    SampleAccumulator += DtSeconds * double(SampleRate);
    const int32 NumFramesToRender = int32(FMath::FloorToDouble(SampleAccumulator + 1.e-9));
    if (NumFramesToRender <= 0)
    {
        return 0;
    }
    SampleAccumulator -= double(NumFramesToRender);

    const int32 TotalSamples = NumFramesToRender * NumChannels;
    if (FloatScratch.Num() < TotalSamples)
    {
        FloatScratch.SetNumUninitialized(TotalSamples);
    }
    if (PcmScratch.Num() < TotalSamples)
    {
        PcmScratch.SetNumUninitialized(TotalSamples);
    }

    if (bHasStagedFrame)
    {
        Voice->Render(StagedFrame, FloatScratch.GetData(), NumFramesToRender);
    }
    else
    {
        FMemory::Memzero(FloatScratch.GetData(), sizeof(float) * TotalSamples);
    }

    for (int32 I = 0; I < TotalSamples; ++I)
    {
        const float Raw = FloatScratch[I];
        const float Clean = FMath::IsFinite(Raw) ? FMath::Clamp(Raw, -1.f, 1.f) : 0.f;
        PeakAbs = FMath::Max(PeakAbs, FMath::Abs(Clean));
        SumSquares += double(Clean) * double(Clean);
        const int32 Scaled = FMath::RoundToInt(Clean * 32767.f);
        PcmScratch[I] = int16(FMath::Clamp(Scaled, -32768, 32767));
    }

    File->Serialize(PcmScratch.GetData(), int64(TotalSamples) * int64(sizeof(int16)));
    TotalAudioFrames += uint64(NumFramesToRender);
    ++CapturedVideoFrames;
    return NumFramesToRender;
}

double FOfflineWavCapturer::GetRmsLinear() const
{
    const double Denom = double(TotalAudioFrames) * double(NumChannels);
    return (Denom > 0.0) ? FMath::Sqrt(SumSquares / Denom) : 0.0;
}

bool FOfflineWavCapturer::Close()
{
    bool bOk = true;
    if (File)
    {
        const uint64 DataBytes64 = TotalAudioFrames * uint64(NumChannels) * uint64(sizeof(int16));
        const uint32 DataBytes32 = uint32(FMath::Min<uint64>(DataBytes64, uint64(MAX_uint32 - 36u)));
        uint8 FinalHeader[44] = {};
        WriteWavHeaderBytes(FinalHeader, SampleRate, NumChannels, DataBytes32);
        File->Seek(0);
        File->Serialize(FinalHeader, sizeof(FinalHeader));
        File->Flush();
        bOk = !File->IsError() && File->Close();
        File.Reset();
    }
    Voice.Reset();
    return bOk;
}
}
