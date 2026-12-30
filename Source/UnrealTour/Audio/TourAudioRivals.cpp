#include "TourSound.h"
#include "TourAudioPackProfile.h"
#include "TourAudioPowertrainProfile.h"

namespace TourSound
{
using namespace TourAudio;

float FVoice::DetuneForCar(int32 CarIndex)
{
    return RivalSynthTuning::DetuneTable[uint32(FMath::Max(CarIndex, 0)) & 7u];
}

void FVoice::FRivalVoice::Reset()
{
    CarIndex = -1;
    Profile = EVehicleProfile::GT3_V10;
    bActive = false;
    bReleasing = false;
    bHeroTier = true;
    SlotEnv = 0.f;
    Detune = 1.f;
    TimbreTilt = 0.f;
    Rpm = 950.f; SpeedKph = 0.f; Throttle = 0.f;
    PrevThrottle = 0.f; Lift = 0.f; PopCooldown = 0.f;
    LoadSmooth = 0.f; Overrun = 0.f;
    TurboBoost = 0.f; PrevTurboBoost = 0.f; TurboFlutterCooldown = 0.f;
    MotorRpm = 0.f; MotorLoad = 0.f; RegenLoad = 0.f;
    TireScrub = 0.f; Kerb = 0.f;
    WetSpray = 0.f; PuddleDepthMm = 0.f;
    PuddleBurstEnv = 0.f; PuddleDebounceS = 0.f; PrevPuddleDepthMm = 0.f;
    bInPuddle = false;
    DistanceM = 100.f; Pan = 0.f; FrontDot = 0.f; ElevationDot = 0.f; ExhaustDot = 0.f;
    Occlusion = 0.f;
    BrakeSqueal = 0.f; Lockup = 0.f; OffTrackSpray = 0.f;
    WallDistM = 100.f; WallPan = 0.f;
    Doppler = 1.f;
    UnderpassBoost = 0.f;
    Cut = 0.f; Blip = 0.f;
    Gear = 0;
    bCutEngaged = false;
    bBlipEngaged = false;
    bJustSnapped = false;
    StealFadeOut = 0.f;
    StealFadeTime = 0.f;
    GbPhase0 = 0.f;
    GbPhase1 = 0.f;
    GbMeshBp.Reset();
    EvLowPos = EvHighPos = EvRegenPos = SquealPos = KerbPos = 0.0;
    Waveguide.Reset(0x952ce931u);
    Gt3CrankPhase720 = 0.0;
    LastShiftEventCounter = 0u;
    LastBackfireEventId = 0u;
    PrevShiftPhase = 0u;
    MechClickTimerS = 0.f;
    MechClickSignedGain = 0.f;
    MechClickLp = 0.f;
    CloseOverrunCrackleEnv = 0.f;
    CloseCrackleBp.Reset();
    LastCloseCrackleProfile = EVehicleProfile::Count;
    MidFieldNoseLp = 0.f;
    MidFieldFormant.Reset();
    MidFieldFormant.SetBypass();
    LastMidFieldProfile = EVehicleProfile::Count;
    for (int32 I = 0; I < MaxRivalOneShots; ++I) OneShots[I] = {};
    ExhaustFormant0.Reset();
    ExhaustFormant0.SetBypass();
    ExhaustFormant1.Reset();
    ExhaustFormant1.SetBypass();
    NoseLp.Reset();
    NoseLp.SetBypass();
    LastFilterProfile = EVehicleProfile::Count;
    LastRearFactor = -1.f;
    LastNoseFactor = -1.f;
    AirLp = 0.f;
    AirLp2 = 0.f;
    EvSpreadPhase = 0.f;
    PrevGainL = PrevGainR = PrevRefGain = 0.f;
    Itd.Reset();
    NearLowShelf.Reset();
    NearLowShelf.SetBypass();
    LastNearLowBoostDb = 0.f;
    IldFarEarLp = 0.f;
    PinnaShelfBq.Reset();
    PinnaShelfBq.SetBypass();
    PinnaNotchBq.Reset();
    PinnaNotchBq.SetBypass();
    LastPinnaFront = -10.f;
    LastPinnaElev = -10.f;
    LastPinnaDistW = -1.f;
    RivBrakeSqBp.Reset();
    RivLockBp.Reset();
    RivOffTrackBp.Reset();
    bRivSurfFiltersInit = false;
    SprayBp.Reset();
    SprayHpLp = 0.f;
    LastSprayHz = 0.f;
    SprayRng.Reset(0x6d2b79f5u);
    WhooshBp.Reset();
    WhooshEnv = 0.f;
    WhooshBowLp = 0.f;
    LastWhooshHz = 0.f;
    PrevFrontDot = 0.f;
    LastTarget = {};
}

void FVoice::FRivalVoice::BindNewCar(const FRivalFrame& Target, bool bInHeroTier)
{
    namespace RS = RivalSynthTuning;
    Reset();
    CarIndex = Target.CarIndex;
    Profile = Target.Profile;
    bActive = true;
    bReleasing = false;
    bHeroTier = bInHeroTier;
    SlotEnv = 0.f;
    Detune = DetuneForCar(CarIndex);
    TimbreTilt = RS::TimbreTiltTable[uint32(FMath::Max(CarIndex, 0)) & 7u];

    const float MaxRpmCap = IsGt3IceProfile(Profile) ? GetEngineAudioProfile(Profile).MaxRpm : RS::DefaultMaxRpm;
    Rpm = FMath::Clamp(FMath::IsFinite(Target.Rpm) ? Target.Rpm : RS::DefaultRpm, RS::MinRpm, MaxRpmCap);
    SpeedKph = FMath::Clamp(FMath::IsFinite(Target.SpeedKph) ? Target.SpeedKph : 0.f, 0.f, RS::MaxSpeedKph);
    Throttle = Unit(FMath::IsFinite(Target.Throttle) ? Target.Throttle : 0.f);
    PrevThrottle = Throttle;
    Lift = 0.f;
    PopCooldown = 0.f;
    const FEngineAudioProfile& InitProf = GetEngineAudioProfile(Profile);
    const float Rev = IsGt3IceProfile(Profile)
        ? Unit((Rpm - InitProf.RevBaseRpm) / FMath::Max(InitProf.RevSpanRpm, 1.f))
        : Unit((Rpm - 1200.f) / 7400.f);
    if (IsGt3IceProfile(Profile))
    {
        LoadSmooth = (Target.EngineTorqueNorm >= 0.f && FMath::IsFinite(Target.EngineTorqueNorm))
            ? Unit(Target.EngineTorqueNorm)
            : Unit(Throttle * 0.92f);
        Overrun = Unit((Rev - PowertrainSynthTuning::LegacyOverrunRevBase) * PowertrainSynthTuning::LegacyOverrunRevSlope)
            * Unit(1.f - PowertrainSynthTuning::LegacyOverrunThrSlope * Throttle);
        MechClickTimerS = 0.f;
        MechClickSignedGain = 0.f;
        MechClickLp = 0.f;
        PrevShiftPhase = Target.ShiftPhase;
    }
    else
    {
        LoadSmooth = Unit(Target.MotorLoad);
        Overrun = Unit(Target.RegenLoad);
        MotorRpm = FMath::Clamp(FMath::IsFinite(Target.MotorRpm) ? Target.MotorRpm : 0.f, 0.f, RS::EvMaxMotorRpm);
        MotorLoad = Unit(FMath::IsFinite(Target.MotorLoad) ? Target.MotorLoad : 0.f);
        RegenLoad = Unit(FMath::IsFinite(Target.RegenLoad) ? Target.RegenLoad : 0.f);
    }
    TireScrub = FMath::Clamp(FMath::IsFinite(Target.TireScrub) ? Target.TireScrub : 0.f, 0.f, 2.f);
    Kerb = FMath::Clamp(FMath::IsFinite(Target.Kerb) ? Target.Kerb : 0.f, 0.f, 2.f);
    WetSpray = Unit(FMath::IsFinite(Target.WetSpray) ? Target.WetSpray : 0.f);
    PuddleDepthMm = FMath::Clamp(FMath::IsFinite(Target.PuddleDepthMm) ? Target.PuddleDepthMm : 0.f, 0.f, RS::MaxPuddleMm);
    PrevPuddleDepthMm = PuddleDepthMm;
    bInPuddle = (PuddleDepthMm >= RS::PuddleOnsetMm);
    SprayRng.Reset(0x6d2b79f5u ^ (uint32(FMath::Max(CarIndex, 0) + 1) * 2654435761u));
    DistanceM = FMath::Max(FMath::IsFinite(Target.DistanceM) ? Target.DistanceM : RS::DefaultDistM, RS::MinDistM);
    Pan = FMath::Clamp(FMath::IsFinite(Target.Pan) ? Target.Pan : 0.f, -1.f, 1.f);
    FrontDot = FMath::Clamp(FMath::IsFinite(Target.FrontDot) ? Target.FrontDot : 0.f, -1.f, 1.f);
    PrevFrontDot = FrontDot;
    ElevationDot = FMath::Clamp(FMath::IsFinite(Target.ElevationDot) ? Target.ElevationDot : 0.f, -1.f, 1.f);
    ExhaustDot = FMath::Clamp(FMath::IsFinite(Target.ExhaustDot) ? Target.ExhaustDot : 0.f, -1.f, 1.f);
    Occlusion = Unit(FMath::IsFinite(Target.Occlusion) ? Target.Occlusion : 0.f);
    BrakeSqueal = Unit(FMath::IsFinite(Target.BrakeSqueal) ? Target.BrakeSqueal : 0.f);
    Lockup = Unit(FMath::IsFinite(Target.Lockup) ? Target.Lockup : 0.f);
    OffTrackSpray = Unit(FMath::IsFinite(Target.OffTrackSpray) ? Target.OffTrackSpray : 0.f);
    WallDistM = FMath::IsFinite(Target.WallDistM) ? FMath::Clamp(Target.WallDistM, 0.25f, 100.f) : 100.f;
    WallPan = FMath::IsFinite(Target.WallPan) ? FMath::Clamp(Target.WallPan, -1.f, 1.f) : 0.f;
    Doppler = FSpatializer::ComputeDopplerRatio(Target.RadialVelMps);
    UnderpassBoost = FMath::Clamp(FMath::IsFinite(Target.UnderpassBoost) ? Target.UnderpassBoost : 0.f, 0.f, UnderpassReverbBoostMax);
    Gear = Target.Gear;
    Cut = Unit(Target.PhysicsShiftCut);
    Blip = Unit(Target.PhysicsBlip);
    bCutEngaged = Cut > PowertrainSynthTuning::ShiftEdgeCutOn || (IsGt3IceProfile(Profile) && Target.ShiftPhase == uint8(EShiftPhase::UpshiftCut));
    bBlipEngaged = Blip > PowertrainSynthTuning::ShiftEdgeBlipOn || (IsGt3IceProfile(Profile) && Target.ShiftPhase == uint8(EShiftPhase::DownshiftBlip));

    const uint32 Seed = uint32(FMath::Max(CarIndex, 0) + 1);
    GbPhase0 = float(Seed & 7u) * 0.125f;
    GbPhase1 = float((Seed + 3u) & 7u) * 0.125f;
    if (IsGt3IceProfile(Profile))
    {
        Waveguide.Reset(0x952ce931u ^ (Seed * 2654435761u));
        Gt3CrankPhase720 = double(Seed & 15u) * 0.0625;
        LastShiftEventCounter = Target.ShiftEventCounter;
        LastBackfireEventId = Target.BackfireEventId;
    }
    else
    {
        EvLowPos = double(Seed * 5381u);
        EvHighPos = double(Seed * 4219u);
        EvRegenPos = double(Seed * 3571u);
    }
    SquealPos = double(Seed * 2903u);
    KerbPos = double(Seed * 1789u);
    LastTarget = Target;
}

void FVoice::FRivalVoice::SnapForTvCut(const FRivalFrame& Target)
{
    SlotEnv = 1.f;
    bReleasing = false;
    DistanceM = FMath::Max(FMath::IsFinite(Target.DistanceM) ? Target.DistanceM : 100.f, 0.5f);
    Pan = FMath::Clamp(FMath::IsFinite(Target.Pan) ? Target.Pan : 0.f, -1.f, 1.f);
    FrontDot = FMath::Clamp(FMath::IsFinite(Target.FrontDot) ? Target.FrontDot : 0.f, -1.f, 1.f);
    PrevFrontDot = FrontDot;
    ElevationDot = FMath::Clamp(FMath::IsFinite(Target.ElevationDot) ? Target.ElevationDot : 0.f, -1.f, 1.f);
    ExhaustDot = FMath::Clamp(FMath::IsFinite(Target.ExhaustDot) ? Target.ExhaustDot : 0.f, -1.f, 1.f);
    Occlusion = Unit(FMath::IsFinite(Target.Occlusion) ? Target.Occlusion : 0.f);
    WallDistM = FMath::IsFinite(Target.WallDistM) ? FMath::Clamp(Target.WallDistM, 0.25f, 100.f) : 100.f;
    WallPan = FMath::IsFinite(Target.WallPan) ? FMath::Clamp(Target.WallPan, -1.f, 1.f) : 0.f;
    Doppler = FSpatializer::ComputeDopplerRatio(Target.RadialVelMps);
    UnderpassBoost = FMath::Clamp(FMath::IsFinite(Target.UnderpassBoost) ? Target.UnderpassBoost : 0.f, 0.f, UnderpassReverbBoostMax);
    AirLp = 0.f;
    AirLp2 = 0.f;
    MidFieldNoseLp = 0.f;
    MidFieldFormant.Reset();
    CloseOverrunCrackleEnv = 0.f;
    CloseCrackleBp.Reset();
    Itd.Reset();
    NearLowShelf.Reset();
    NearLowShelf.SetBypass();
    LastNearLowBoostDb = 0.f;
    IldFarEarLp = 0.f;
    PinnaShelfBq.Reset();
    PinnaShelfBq.SetBypass();
    PinnaNotchBq.Reset();
    PinnaNotchBq.SetBypass();
    LastPinnaFront = -10.f;
    LastPinnaElev = -10.f;
    LastPinnaDistW = -1.f;
    ExhaustFormant0.Reset();
    ExhaustFormant1.Reset();
    NoseLp.Reset();
    SprayBp.Reset();
    SprayHpLp = 0.f;
    LastSprayHz = 0.f;
    WhooshBp.Reset();
    WhooshEnv = 0.f;
    WhooshBowLp = 0.f;
    LastWhooshHz = 0.f;
    PrevFrontDot = FrontDot;
    WetSpray = Unit(FMath::IsFinite(Target.WetSpray) ? Target.WetSpray : 0.f);
    PuddleDepthMm = FMath::Clamp(FMath::IsFinite(Target.PuddleDepthMm) ? Target.PuddleDepthMm : 0.f, 0.f, 15.f);
    PrevPuddleDepthMm = PuddleDepthMm;
    PuddleBurstEnv = 0.f;
    PuddleDebounceS = 0.f;
    bInPuddle = (PuddleDepthMm >= 1.5f);
    LastRearFactor = -1.f;
    LastNoseFactor = -1.f;
    StealFadeOut = 0.f;
    StealFadeTime = 0.f;
    if (IsGt3IceProfile(Profile))
    {
        // Clear any in-flight pitchless mechanical shift click across TV camera hard-cuts.
        MechClickTimerS = 0.f;
        MechClickSignedGain = 0.f;
        MechClickLp = 0.f;
    }
    bJustSnapped = true;
}

void FVoice::FRivalVoice::TriggerOneShot(const FSample& Sample, float Pitch, float Gain)
{
    namespace RS = RivalSynthTuning;
    if (!Sample.bLoaded || Sample.NumFrames < 16 || Gain <= RS::OneShotGainMin) return;
    int32 Slot = 0;
    double BestCursor = -1.0;
    for (int32 I = 0; I < MaxRivalOneShots; ++I)
    {
        if (!OneShots[I].bActive) { Slot = I; break; }
        if (OneShots[I].Cursor > BestCursor) { BestCursor = OneShots[I].Cursor; Slot = I; }
    }
    if (OneShots[Slot].bActive && FMath::Abs(OneShots[Slot].LastOut) > 1e-5f)
    {
        StealFadeOut = OneShots[Slot].LastOut;
        StealFadeTime = RS::StealFadeSec;
    }
    OneShots[Slot] = {&Sample, 0.0, FMath::Clamp(Pitch, RS::OneShotPitchMin, RS::OneShotPitchMax), Gain, 0.0f, 0.0f, true};
}

void FVoice::UpdateRivalSlots(const FFrame& Target)
{
    const int32 Num = FMath::Clamp(int32(Target.NumRivals), 0, MaxRivals);
    bool bMatchedTarget[MaxRivals] = {};

    for (int32 V = 0; V < MaxRivals; ++V)
    {
        FRivalVoice& RV = RivalVoices[V];
        if (!RV.bActive) continue;
        int32 FoundIdx = INDEX_NONE;
        for (int32 T = 0; T < Num; ++T)
        {
            if (Target.RivalSlots[T].CarIndex == RV.CarIndex && Target.RivalSlots[T].CarIndex >= 0 && !bMatchedTarget[T])
            {
                FoundIdx = T;
                break;
            }
        }
        if (FoundIdx != INDEX_NONE)
        {
            bMatchedTarget[FoundIdx] = true;
            const FRivalFrame& RF = Target.RivalSlots[FoundIdx];
            if (RF.Profile != RV.Profile)
            {
                RV.bReleasing = true;
            }
            else
            {
                RV.bReleasing = false;
                RV.bHeroTier = (FoundIdx < MaxHeroRivals);
                RV.LastTarget = RF;
            }
        }
        else
        {
            RV.bReleasing = true;
        }
    }

    for (int32 T = 0; T < Num; ++T)
    {
        if (bMatchedTarget[T] || Target.RivalSlots[T].CarIndex < 0) continue;
        int32 FreeSlot = INDEX_NONE;
        for (int32 V = 0; V < MaxRivals; ++V)
        {
            if (!RivalVoices[V].bActive)
            {
                FreeSlot = V;
                break;
            }
        }
        if (FreeSlot != INDEX_NONE)
        {
            RivalVoices[FreeSlot].BindNewCar(Target.RivalSlots[T], T < MaxHeroRivals);
            bMatchedTarget[T] = true;
        }
    }
}

void FVoice::RenderRivalSubBlock(int32 Count)
{
    namespace PA = PackAcoustics;
    namespace RS = RivalSynthTuning;
    namespace PTA = PowertrainAcoustics;
    namespace PS = PowertrainSynthTuning;
    FAudioBusStrip& RivalBus = Mixer.Bus(EAudioBus::RivalPowertrain);
    FAudioBusStrip& AeroBus  = Mixer.Bus(EAudioBus::AeroWind);
    float* CloseOutL = RivalBus.BufL;
    float* CloseOutR = RivalBus.BufR;
    float* FarOutL   = Mixer.GetFarRivalBufL();
    float* FarOutR   = Mixer.GetFarRivalBufR();
    float* RevSendBufL = Mixer.GetReverbSendBufferL();
    float* RevSendBufR = Mixer.GetReverbSendBufferR();

    const float SubDt = Dt * float(Count);
    const float InvCount = 1.f / float(FMath::Max(Count, 1));
    const float SubSlow = ComputeRateEnvCoef(SubDt, PA::PowertrainSlowRateHz);
    const float SubSpatial = ComputeRateEnvCoef(SubDt, PA::SpatialTrackRateHz);
    const float SubDoppler = ComputeRateEnvCoef(SubDt, PA::DopplerTrackRateHz);
    const float SubFast = ComputeRateEnvCoef(SubDt, PA::TireFastRateHz);
    const float AttackStep = ComputeRateEnvCoef(SubDt, PA::SlotAttackRateHz);
    const float ReleaseStep = ComputeRateEnvCoef(SubDt, PA::SlotReleaseRateHz);
    const float RateScale = PA::NominalSampleRateHz / Rate;
    const float HoodTrim = Unit(Persp.Enclosure);
    const float FarTrim = Unit(Persp.ExteriorDist);
    // Audio 4.0 Wave 4.0A: Stereo Speakers/TV mode bypasses headphone micro-ITD & narrow 6.5 kHz pinna notches
    // to eliminate room-crosstalk comb filtering while preserving speaker-safe constant-power panning & gentle LPF.
    const bool bSpeakerMode = (State.AudioOutputMode == static_cast<uint8>(EAudioOutputMode::Speakers));

    float EffectivePackCount = 0.f;
    int32 ActiveRivalsNow = 0;
    for (int32 V = 0; V < MaxRivals; ++V)
    {
        const FRivalVoice& RV = RivalVoices[V];
        if (!RV.bActive) continue;
        ++ActiveRivalsNow;
        const float DistW = FMath::Clamp(PA::PackNormRefDistM / FMath::Max(RV.DistanceM, PA::PackNormRefDistM), PA::PackNormMinWeight, 1.f);
        EffectivePackCount += RV.SlotEnv * DistW;
    }
    const float TargetPackNorm = (ActiveRivalsNow <= 1) ? 1.f : PA::ComputePackPowerNormGain(EffectivePackCount);
    PackNormGainSmooth += ComputeRateEnvCoef(SubDt, PA::PackNormSmoothRateHz) * (TargetPackNorm - PackNormGainSmooth);
    const float ContPackGain = PackNormGainSmooth;
    const float TransPackGain = FMath::Lerp(1.f, PackNormGainSmooth, PA::TransientPackBypassBlend);

    const float RivalWet = (RS::WetBase + RS::WetFarSpan * FarTrim) * (1.f - RS::WetHoodAtten * HoodTrim) * RS::WetParityScale;
    const float RivalBusScale = RivalBus.bMuted ? 0.f : FMath::Max(RivalBus.Fader, 0.f);
    const float RevSendScale = RivalWet * RivalBusScale;

    const bool bZoneReflective = (State.SpatialZone != ESpatialZoneKind::Open)
        || (State.WallDistanceM < State.WallMaxDistM);
    const float ZoneWallBase = bZoneReflective
        ? ((State.SpatialZone == ESpatialZoneKind::UnderpassBridge) ? RS::ZoneUnderpassBase
            : ((State.SpatialZone == ESpatialZoneKind::ConcreteWall) ? RS::ZoneConcreteBase
            : ((State.SpatialZone == ESpatialZoneKind::Grandstand) ? RS::ZoneGrandstandBase
            : ((State.SpatialZone == ESpatialZoneKind::ForestCorridor) ? RS::ZoneForestBase : RS::ZoneDefaultBase))))
            * PA::RivalZoneWallSendScale * FMath::Lerp(1.f, RS::ZoneHoodScale, HoodTrim) * RivalBusScale
        : 0.f;

    // Audio 3.0 Wave 3.0A Pillar 1: Collect up to 4 active GT3 Mid-Field Far rivals into a 4-wide SoA SIMD batch
    // (SIMD waveguide + SIMD MidFieldFormant + SIMD AirLp, zero heap allocation).
    struct FDeferredFarGt3
    {
        int32 SlotIdx = 0;
        FFarRivalBatchParams WaveParams;
        float MidOrientGain = 1.f;
        float MidNose = 0.f;
        float MidNoseWet = 0.f;
        float MidNoseLpCoef = 0.f;
        float AirCoef = 0.5f;
        float GainL = 0.f, StepGainL = 0.f;
        float GainR = 0.f, StepGainR = 0.f;
        float RefGain = 0.f, StepRefGain = 0.f;
        float RevPanL = 0.7071f, RevPanR = 0.7071f;
        float ItdDelaySamples = 0.f;
        bool bDelayLeft = false;
        float* OutL = nullptr;
        float* OutR = nullptr;
        double T2CrankInc = 0.0;
    };
    FDeferredFarGt3 FarBatch[4];
    int32 FarBatchCount = 0;

    for (int32 V = 0; V < MaxRivals; ++V)
    {
        FRivalVoice& RV = RivalVoices[V];
        if (!RV.bActive) continue;

        const FRivalFrame& Src = RV.LastTarget;
        const float TargetEnv = RV.bReleasing ? 0.f : 1.f;
        RV.SlotEnv += (RV.bReleasing ? ReleaseStep : AttackStep) * (TargetEnv - RV.SlotEnv);
        if (RV.bReleasing && RV.SlotEnv < PA::SlotSilenceEpsilon)
        {
            RV.Reset();
            continue;
        }

        const float RivalMaxRpm = IsGt3IceProfile(RV.Profile) ? GetEngineAudioProfile(RV.Profile).MaxRpm : RS::DefaultMaxRpm;
        const float TargetRpm = FMath::Clamp(FMath::IsFinite(Src.Rpm) ? Src.Rpm : RS::DefaultRpm, RS::MinRpm, RivalMaxRpm);
        const float TargetSpeed = FMath::Clamp(FMath::IsFinite(Src.SpeedKph) ? Src.SpeedKph : 0.f, 0.f, RS::MaxSpeedKph);
        const float TargetThr = Unit(FMath::IsFinite(Src.Throttle) ? Src.Throttle : 0.f);
        const float TargetDist = FMath::Max(FMath::IsFinite(Src.DistanceM) ? Src.DistanceM : RS::FallbackDistM, RS::MinDistM);
        const float TargetPan = FMath::Clamp(FMath::IsFinite(Src.Pan) ? Src.Pan : 0.f, -1.f, 1.f);
        const float TargetFront = FMath::Clamp(FMath::IsFinite(Src.FrontDot) ? Src.FrontDot : 0.f, -1.f, 1.f);
        const float TargetElev = FMath::Clamp(FMath::IsFinite(Src.ElevationDot) ? Src.ElevationDot : 0.f, -1.f, 1.f);
        const float TargetExhaust = FMath::Clamp(FMath::IsFinite(Src.ExhaustDot) ? Src.ExhaustDot : 0.f, -1.f, 1.f);
        const float TargetOccl = Unit(FMath::IsFinite(Src.Occlusion) ? Src.Occlusion : 0.f);
        const float TargetUnderpass = FMath::Clamp(FMath::IsFinite(Src.UnderpassBoost) ? Src.UnderpassBoost : 0.f, 0.f, UnderpassReverbBoostMax);
        const float Closing = FMath::Clamp(FMath::IsFinite(Src.RadialVelMps) ? Src.RadialVelMps : 0.f, -RS::MaxClosingMps, RS::MaxClosingMps);
        const float TargetDoppler = FSpatializer::ComputeDopplerRatio(Closing);

        const bool bHero = RV.bHeroTier;
        if (bHero && IsGt3IceProfile(RV.Profile))
        {
            const EShiftPhase CurPhase = static_cast<EShiftPhase>(Src.ShiftPhase);
            const bool bFastShiftWin = (CurPhase == EShiftPhase::UpshiftCut || CurPhase == EShiftPhase::DownshiftBlip)
                || (Src.bPhysicsGearbox && (Src.PhysicsShiftCut > PS::LegacyCutGate || Src.PhysicsBlip > PS::LegacyBlipGate));
            const float RpmTau = bFastShiftWin ? PTA::RpmShiftFastTauSec : PTA::RpmNormalTrackTauSec;
            RV.Rpm += ComputeTauEnvCoef(SubDt, RpmTau) * (TargetRpm - RV.Rpm);
        }
        else
        {
            RV.Rpm += SubSlow * (TargetRpm - RV.Rpm);
        }
        RV.SpeedKph += SubSlow * (TargetSpeed - RV.SpeedKph);
        RV.Throttle += SubSlow * (TargetThr - RV.Throttle);
        RV.DistanceM += SubSpatial * (TargetDist - RV.DistanceM);
        RV.Pan += SubSpatial * (TargetPan - RV.Pan);
        RV.FrontDot += SubSpatial * (TargetFront - RV.FrontDot);
        RV.ElevationDot += SubSpatial * (TargetElev - RV.ElevationDot);
        RV.ExhaustDot += SubSpatial * (TargetExhaust - RV.ExhaustDot);
        RV.Occlusion += SubSpatial * (TargetOccl - RV.Occlusion);
        RV.UnderpassBoost += SubSlow * (TargetUnderpass - RV.UnderpassBoost);
        RV.Doppler += SubDoppler * (TargetDoppler - RV.Doppler);

        if (bHero)
        {
            RV.TireScrub += SubFast * (FMath::Clamp(FMath::IsFinite(Src.TireScrub) ? Src.TireScrub : 0.f, 0.f, 2.f) - RV.TireScrub);
            RV.Kerb += SubFast * (FMath::Clamp(FMath::IsFinite(Src.Kerb) ? Src.Kerb : 0.f, 0.f, 2.f) - RV.Kerb);
            RV.BrakeSqueal += SubFast * (Unit(FMath::IsFinite(Src.BrakeSqueal) ? Src.BrakeSqueal : 0.f) - RV.BrakeSqueal);
            RV.Lockup += SubFast * (Unit(FMath::IsFinite(Src.Lockup) ? Src.Lockup : 0.f) - RV.Lockup);
            RV.OffTrackSpray += SubFast * (Unit(FMath::IsFinite(Src.OffTrackSpray) ? Src.OffTrackSpray : 0.f) - RV.OffTrackSpray);
            if (Src.WallDistM < 99.f || RV.WallDistM < 99.f)
            {
                const float TargetWallDist = FMath::IsFinite(Src.WallDistM) ? FMath::Clamp(Src.WallDistM, 0.25f, 100.f) : 100.f;
                const float TargetWallPan  = FMath::IsFinite(Src.WallPan) ? FMath::Clamp(Src.WallPan, -1.f, 1.f) : 0.f;
                RV.WallDistM += SubSpatial * (TargetWallDist - RV.WallDistM);
                RV.WallPan   += SubSpatial * (TargetWallPan  - RV.WallPan);
            }
            RV.WetSpray += SubSlow * (Unit(FMath::IsFinite(Src.WetSpray) ? Src.WetSpray : 0.f) - RV.WetSpray);
            const float TargetPuddle = FMath::Clamp(FMath::IsFinite(Src.PuddleDepthMm) ? Src.PuddleDepthMm : 0.f, 0.f, RS::MaxPuddleMm);
            RV.PuddleDepthMm = TargetPuddle;
            RV.PuddleDebounceS = FMath::Max(0.f, RV.PuddleDebounceS - SubDt);
            const bool bRivDeep = (TargetPuddle >= RS::PuddleOnsetMm) && (RV.SpeedKph > RS::PuddleMinSpeedKph) && (RV.DistanceM <= PA::SprayMaxDistM);
            const bool bRivRise = bRivDeep && (!RV.bInPuddle || (TargetPuddle - RV.PrevPuddleDepthMm >= RS::PuddleRiseDeltaMm));
            if (bRivRise && RV.PuddleDebounceS <= 0.f)
            {
                const float DepthNorm = FMath::Clamp((TargetPuddle - RS::PuddleHystMm) / RS::PuddleDepthSpanMm, PS::DriveClutchOffset, PS::IntakeHelmThrExp);
                RV.PuddleBurstEnv = FMath::Max(RV.PuddleBurstEnv, DepthNorm * FMath::Clamp(RV.SpeedKph / RS::PuddleRefSpeedKph, PS::DriveClutchSpan, 1.2f));
                RV.PuddleDebounceS = PA::PuddleDebounceSec;
            }
            RV.bInPuddle = (TargetPuddle >= RS::PuddleHystMm);
            RV.PrevPuddleDepthMm = TargetPuddle;
        }

        if (IsGt3IceProfile(RV.Profile))
        {
            const FEngineAudioProfile& EngProf = GetEngineAudioProfile(RV.Profile);
            const float Rev = Unit((RV.Rpm - EngProf.RevBaseRpm) / FMath::Max(EngProf.RevSpanRpm, 1.f));
            if (bHero)
            {
                const EShiftPhase CurPhase = static_cast<EShiftPhase>(Src.ShiftPhase);
                const EShiftPhase OldPhase = static_cast<EShiftPhase>(FMath::Min<uint8>(RV.PrevShiftPhase, 4u));
                const bool bRivalHasWave0 = (Src.EngineTorqueNorm >= 0.f || Src.ShiftPhase != 0u ||
                    Src.ShiftEventCounter != 0u || Src.BackfireEventId != 0u);

                const float TargetCut = Src.bPhysicsGearbox
                    ? ((CurPhase == EShiftPhase::UpshiftCut) ? 1.f : Unit(Src.PhysicsShiftCut))
                    : 0.f;
                const float TargetBlip = Src.bPhysicsGearbox
                    ? ((CurPhase == EShiftPhase::DownshiftBlip) ? FMath::Max(Unit(Src.PhysicsBlip), PS::LegacyOverrunDrvScale) : Unit(Src.PhysicsBlip))
                    : 0.f;
                const float CutTau = (TargetCut >= RV.Cut) ? PTA::ShiftCutAttackTauSec : PTA::ShiftCutReleaseTauSec;
                const float BlipTau = (TargetBlip >= RV.Blip) ? PTA::ShiftBlipAttackTauSec : PTA::ShiftBlipReleaseTauSec;
                RV.Cut += ComputeTauEnvCoef(SubDt, CutTau) * (TargetCut - RV.Cut);
                RV.Blip += ComputeTauEnvCoef(SubDt, BlipTau) * (TargetBlip - RV.Blip);

                const float TargetLoad = (Src.EngineTorqueNorm >= 0.f && FMath::IsFinite(Src.EngineTorqueNorm))
                    ? Unit(Src.EngineTorqueNorm)
                    : Unit(RV.Throttle * 0.92f + 0.75f * RV.Blip);
                const float LoadTau = (TargetLoad >= RV.LoadSmooth) ? PTA::LoadAttackTauSec : PTA::LoadReleaseTauSec;
                RV.LoadSmooth += ComputeTauEnvCoef(SubDt, LoadTau) * (TargetLoad - RV.LoadSmooth);
                const float TargetOverrun = Unit((Rev - PS::LegacyOverrunRevBase) * PS::LegacyOverrunRevSlope) * Unit(1.f - PS::LegacyOverrunThrSlope * RV.Throttle);
                RV.Overrun += SubSlow * (TargetOverrun - RV.Overrun);

                auto PickOneShot = [&](ESampleGroup Group) -> const FSample*
                {
                    const int32 GIdx = FMath::Clamp(static_cast<int32>(Group), 0, NumSampleGroups - 1);
                    return Bank->PickGroupSample(Group, GroupCursors[GIdx]);
                };
                auto TriggerRivalMech = [&](bool bDogRingLock, float Gain)
                {
                    RV.MechClickTimerS = PS::WallSlapGainEps;
                    RV.MechClickSignedGain = bDogRingLock ? FMath::Clamp(Gain, PS::DriveZoneOffset, 1.0f) : -FMath::Clamp(Gain, PS::DriveZoneOffset, 1.0f);
                    RV.MechClickLp = 0.f;
                };

                if (EngProf.bTurbocharged)
                {
                    float TargetBoost = 0.f;
                    if (Src.TurboBoost >= 0.f && FMath::IsFinite(Src.TurboBoost))
                    {
                        TargetBoost = Unit(Src.TurboBoost);
                    }
                    else
                    {
                        const float ExhaustFlow = FMath::SmoothStep(EngProf.TurboSpoolMinRpm, EngProf.TurboSpoolFullRpm, RV.Rpm);
                        TargetBoost = Unit(ExhaustFlow * (PS::TurboThrBase + PS::TurboThrSpan * RV.Throttle) * (1.f - PS::TurboCutScale * RV.Cut));
                    }
                    const float Tau = (TargetBoost >= RV.TurboBoost) ? EngProf.TurboSpoolTauSec : EngProf.TurboDumpTauSec;
                    RV.PrevTurboBoost = RV.TurboBoost;
                    RV.TurboBoost += ComputeTauEnvCoef(SubDt, FMath::Max(Tau, PS::SnapMinDecaySec)) * (TargetBoost - RV.TurboBoost);
                    RV.TurboFlutterCooldown = FMath::Max(0.f, RV.TurboFlutterCooldown - SubDt);
                    if (RV.PrevTurboBoost > RS::RivalFlutterBoostGate && TargetThr < PS::GbClutchFloor && RV.TurboFlutterCooldown <= 0.f && RV.DistanceM < RS::RivalPopDistMaxM)
                    {
                        const float FlutterFrontScale = PS::LegacyBlipThrottleScale + PTA::OverrunHollowMixScale * Unit(-RV.ExhaustDot);
                        // Audio 3.0 Wave 3.0B Pillar 6: Waveguide-native compressor surge on Hero twin-turbo rivals.
                        RV.Waveguide.TurboUnit.TriggerSurge(
                            FlutterFrontScale * FMath::SmoothStep(PS::ActuatorClickDnGain, PS::LashMonoNegScale, RV.PrevTurboBoost),
                            RV.PrevTurboBoost);
                        RV.TurboFlutterCooldown = RS::RivalFlutterCooldownSec;
                    }
                }
                else
                {
                    RV.TurboBoost = 0.f;
                    RV.PrevTurboBoost = 0.f;
                }

                const float PopRearScale = RS::RivalPopRearBase + RS::RivalPopRearSpan * Unit(RV.ExhaustDot);
                RV.PopCooldown = FMath::Max(0.f, RV.PopCooldown - SubDt);
                if (RV.PrevThrottle > 0.5f && TargetThr < 0.15f)
                {
                    RV.Lift = 1.f;
                    if (!bRivalHasWave0 && RV.PopCooldown <= 0.f && RV.Rpm > 3400.f && RV.DistanceM < RS::RivalPopDistMaxM)
                    {
                        if (const FSample* PopS = PickOneShot(EngProf.ExhaustPopGroup))
                            RV.TriggerOneShot(*PopS, (PS::DownBlipPitchBase + PS::GbGainBase * Unit(RV.Rpm / FMath::Max(Src.RedlineRpm, 1000.f))) * RV.Detune * RV.Doppler, PS::TurboCutScale * PopRearScale);
                        RV.PopCooldown = PS::LegacyPopCooldownBase;
                    }
                }
                RV.PrevThrottle = TargetThr;
                if (!bRivalHasWave0 && RV.Overrun > PS::ShiftEdgeCutOff && RV.Throttle < PS::GbClutchFloor && RV.PopCooldown <= 0.f && RV.DistanceM < RS::RivalPopOverrunDistM)
                {
                    const float Prob = (PS::SnapRevSpan + PS::LegacyOverrunRevSlope * RV.Overrun + PS::LegacyPopOverrunProb * RV.Lift) * EngProf.ExhaustPopProbScale * SubDt;
                    if (Rng.NextUnit() < Prob)
                    {
                        if (const FSample* PopS = PickOneShot(EngProf.ExhaustPopGroup))
                            RV.TriggerOneShot(*PopS, (PS::TurboFlutterPitchBase + PS::TurboShiftCooldownSec * Rev + 0.06f * Rng.NextSigned()) * RV.Detune * RV.Doppler,
                                (PS::ReboundMinAmp + PS::TurboShiftCooldownSec * RV.Overrun) * PopRearScale);
                        RV.PopCooldown = PS::LegacyPopCooldownBase + PS::LegacyPopCooldownSpan * FMath::Abs(Rng.NextSigned());
                    }
                }
                RV.Lift *= FMath::Max(0.f, 1.f - PS::LiftDecayRate * SubDt);

                if (Src.BackfireEventId > RV.LastBackfireEventId && Src.BackfireEventId != 0u)
                {
                    RV.LastBackfireEventId = Src.BackfireEventId;
                    // Audio 3.0 Wave 3.0B Pillar 6: Waveguide-native Hero rival tailpipe backfire (zero ExhaustPop WAV stacking!).
                    RV.Waveguide.TriggerRelightShockwave(0.95f * PopRearScale);
                }

                bool bRivTriggeredUp = false;
                bool bRivTriggeredDn = false;
                if (Src.bPhysicsGearbox)
                {
                    if (Src.Gear < RV.Gear && Src.Gear > 0 && RV.Gear > 0)
                    {
                        RV.bBlipEngaged = false;
                    }

                    const bool bEnterCut = (CurPhase == EShiftPhase::UpshiftCut && OldPhase != EShiftPhase::UpshiftCut)
                        || (CurPhase == EShiftPhase::None && OldPhase == EShiftPhase::None && TargetCut > PS::ShiftEdgeCutOn && !RV.bCutEngaged);
                    if (bEnterCut)
                    {
                        RV.bCutEngaged = true;
                        TriggerRivalMech(false, PS::ActuatorClickUpGain);
                    }

                    const bool bRelightEdge = (OldPhase == EShiftPhase::UpshiftCut &&
                            (CurPhase == EShiftPhase::UpshiftEngage || CurPhase == EShiftPhase::None))
                        || (CurPhase == EShiftPhase::None && OldPhase == EShiftPhase::None && RV.bCutEngaged && TargetCut < PS::ShiftEdgeCutOff);
                    if (bRelightEdge)
                    {
                        RV.bCutEngaged = false;
                        bRivTriggeredUp = true;
                        TriggerRivalMech(true, PS::DogLockUpGain);
                        RV.Waveguide.TriggerRelightShockwave(0.75f * PopRearScale);
                        if (const FSample* UpS = PickOneShot(EngProf.UpshiftBarkGroup))
                            RV.TriggerOneShot(*UpS, (PS::LashMonoNegScale + PS::UpshiftBarkPitchRev * Rev) * RV.Detune * RV.Doppler, RS::RivalUpBarkGain * PopRearScale);
                    }

                    const bool bEnterBlip = (CurPhase == EShiftPhase::DownshiftBlip && OldPhase != EShiftPhase::DownshiftBlip)
                        || (CurPhase == EShiftPhase::None && OldPhase == EShiftPhase::None && TargetBlip > PS::ShiftEdgeBlipOn && !RV.bBlipEngaged);
                    if (bEnterBlip)
                    {
                        RV.bBlipEngaged = true;
                        bRivTriggeredDn = true;
                        TriggerRivalMech(false, PS::DriveClutchSpan);
                        if (const FSample* DnS = PickOneShot(EngProf.DownshiftBlipGroup))
                            RV.TriggerOneShot(*DnS, (0.93f + PS::DownBlipPitchRev * Rev) * RV.Detune * RV.Doppler, RS::RivalDnBlipGain * PopRearScale);
                        ++RivalDownshiftBlipTriggers;
                    }
                    else if (CurPhase != EShiftPhase::DownshiftBlip && TargetBlip < PS::ShiftEdgeBlipOff)
                    {
                        RV.bBlipEngaged = false;
                    }

                    if (CurPhase == EShiftPhase::DownshiftSync && OldPhase != EShiftPhase::DownshiftSync)
                    {
                        TriggerRivalMech(true, PS::ReboundMinAmp);
                    }
                }
                else if (Src.Gear != RV.Gear && Src.Gear > 0 && RV.Gear > 0)
                {
                    if (Src.Gear < RV.Gear)
                    {
                        bRivTriggeredDn = true;
                        TriggerRivalMech(false, PS::DriveClutchSpan);
                        if (const FSample* DnS = PickOneShot(EngProf.DownshiftBlipGroup))
                            RV.TriggerOneShot(*DnS, (PS::DownBlipPitchBase + PS::LegacyUpPopPitchJitter * Rev) * RV.Detune * RV.Doppler, RS::RivalDnBlipGain * PopRearScale);
                        ++RivalDownshiftBlipTriggers;
                    }
                    else
                    {
                        bRivTriggeredUp = true;
                        TriggerRivalMech(true, PS::DogLockDnGain);
                        if (const FSample* UpS = PickOneShot(EngProf.UpshiftBarkGroup))
                            RV.TriggerOneShot(*UpS, (PS::LashMonoNegScale + PS::UpshiftBarkPitchRev * RV.Throttle) * RV.Detune * RV.Doppler, 0.70f * PopRearScale);
                    }
                }

                if (Src.ShiftEventCounter > RV.LastShiftEventCounter)
                {
                    if (!bRivTriggeredUp && !bRivTriggeredDn && OldPhase == EShiftPhase::None && CurPhase == EShiftPhase::None)
                    {
                        TriggerRivalMech(true, PTA::OverrunHollowMixScale);
                        if (const FSample* UpS = PickOneShot(EngProf.UpshiftBarkGroup))
                            RV.TriggerOneShot(*UpS, (PS::LashMonoNegScale + PS::UpshiftBarkPitchRev * Rev) * RV.Detune * RV.Doppler, PS::UpshiftBarkGain * PopRearScale);
                    }
                    RV.LastShiftEventCounter = Src.ShiftEventCounter;
                }
                RV.PrevShiftPhase = Src.ShiftPhase;
            }
            else
            {
                const EShiftPhase CurPhase = static_cast<EShiftPhase>(Src.ShiftPhase);
                const float TargetCut = Src.bPhysicsGearbox
                    ? ((CurPhase == EShiftPhase::UpshiftCut) ? 1.f : Unit(Src.PhysicsShiftCut))
                    : 0.f;
                const float CutTau = (TargetCut >= RV.Cut) ? PTA::ShiftCutAttackTauSec : PS::OverrunMinTauSec;
                RV.Cut += ComputeTauEnvCoef(SubDt, CutTau) * (TargetCut - RV.Cut);
                const float TargetLoad = (Src.EngineTorqueNorm >= 0.f && FMath::IsFinite(Src.EngineTorqueNorm))
                    ? Unit(Src.EngineTorqueNorm)
                    : Unit(RV.Throttle * 0.92f);
                RV.LoadSmooth += SubSlow * (TargetLoad - RV.LoadSmooth);
                RV.Overrun += SubSlow * (Unit((Rev - PS::LegacyOverrunRevBase) * PS::LegacyOverrunRevSlope) * Unit(1.f - PS::LegacyOverrunThrSlope * RV.Throttle) - RV.Overrun);
                RV.Blip = 0.f;
                RV.PrevThrottle = TargetThr;
            }
            RV.Gear = Src.Gear;
        }
        else
        {
            const float SpeedNorm = Unit(RV.SpeedKph / RS::RefSpeedKph);
            const float TargetMotorRpm = (Src.MotorRpm > 10.f) ? Src.MotorRpm : (SpeedNorm * RS::EvRefMotorRpm);
            const float TargetDrive = (Src.MotorLoad > PS::SnapActiveEps) ? Unit(Src.MotorLoad) : (RV.Throttle * (PS::SnapBaseAmp + PS::SnapSpanAmp * Unit(RV.SpeedKph / PS::EvSpeedGateKph)));
            const float TargetRegen = Unit(Src.RegenLoad);
            RV.MotorRpm += SubSlow * (FMath::Clamp(TargetMotorRpm, 0.f, RS::EvMaxMotorRpm) - RV.MotorRpm);
            RV.MotorLoad += SubSlow * (TargetDrive - RV.MotorLoad);
            RV.RegenLoad += SubSlow * (TargetRegen - RV.RegenLoad);
        }

        const float PitchMul = RV.Detune * RV.Doppler * RateScale;
        float PeakResampleStep = 1.f;
        if (RV.Profile == EVehicleProfile::EV_SU7Ultra)
        {
            const float EvNorm = Unit(RV.MotorRpm / RS::EvRefMotorRpm);
            PeakResampleStep = FMath::Clamp(RS::RivalEvHiStepBase + RS::RivalEvHiStepSpan * FMath::Pow(EvNorm, RS::RivalEvHiStepExp), RS::RivalEvHiStepMin, RS::RivalEvHiStepMax) * PitchMul;
        }
        else
        {
            // Audio 3.0B Pillar 6: GT3 rivals use native 48 kHz physical combustion waveguide + procedural turbo/intake
            // (zero sample-resampling aliasing -> keep PeakResampleStep = 1.0!).
            PeakResampleStep = 1.0f;
        }

        FSpatialSourceParams SpParams;
        SpParams.DistanceM = RV.DistanceM;
        SpParams.Pan = RV.Pan;
        SpParams.FrontDot = RV.FrontDot;
        SpParams.ElevationDot = RV.ElevationDot;
        SpParams.ExhaustDot = RV.ExhaustDot;
        SpParams.RadialVelMps = Closing;
        SpParams.Occlusion = RV.Occlusion;
        SpParams.HoodTrim = HoodTrim;
        SpParams.FarTrim = FarTrim;
        SpParams.TimbreTilt = RV.TimbreTilt;
        SpParams.MaxResampleStep = PeakResampleStep;
        SpParams.Category = (RV.Profile == EVehicleProfile::EV_SU7Ultra) ? ESpatialCategory::RivalEV : ESpatialCategory::RivalGT3;
        const FSpatialResult Sp = FSpatializer::Evaluate(SpParams, Rate);

        const float TargetGainL = Sp.GainL * RV.SlotEnv;
        const float TargetGainR = Sp.GainR * RV.SlotEnv;
        // Audio 2.1 Pillar C: Split Close-Hero (< 10 m) vs Far-Pack (>= 10 m) outputs for 3-band HDR,
        // and preserve stereo rival pan into the FDN reverb send!
        const bool bRouteCloseHdr = bHero && (RV.DistanceM < PA::CloseHeroHdrMaxDistM);
        if (bRouteCloseHdr) Mixer.MarkCloseRivalActive();
        else                Mixer.MarkFarRivalActive();
        float* OutL = bRouteCloseHdr ? CloseOutL : FarOutL;
        float* OutR = bRouteCloseHdr ? CloseOutR : FarOutR;
        const float InvSpGain = (Sp.SpatialGain > 1e-5f) ? (1.f / Sp.SpatialGain) : 0.70710678f;
        const float RevPanL = FMath::Clamp(Sp.GainL * InvSpGain * 1.41421356f, 0.f, 1.41421356f);
        const float RevPanR = FMath::Clamp(Sp.GainR * InvSpGain * 1.41421356f, 0.f, 1.41421356f);
        const float RivalUnderpass = FMath::Clamp(RV.UnderpassBoost, 0.f, UnderpassReverbBoostMax);
        const float ZoneDistGate = (bZoneReflective && RV.DistanceM < PA::RivalZoneWallMaxDistM)
            ? (1.f - FMath::SmoothStep(RS::ZoneDistFadeStartM, PA::RivalZoneWallMaxDistM, RV.DistanceM))
            : 0.f;
        const float ZoneWallRefSend = Sp.SpatialGain * ZoneWallBase * ZoneDistGate * RV.SlotEnv;
        const float TargetRefGain = (Sp.ReverbSend * RevSendScale + Sp.SpatialGain * RivalUnderpass * RS::UnderpassSendScale * RivalBusScale) * RV.SlotEnv + ZoneWallRefSend;
        const float AirCoef = Sp.AirLpCoef;
        const bool bUseTwoPoleAa = (PeakResampleStep > RS::TwoPoleAaThreshold) || (RV.Occlusion > GeometricOcclusionAcoustics::TwoPoleThresh);

        if (RV.bJustSnapped)
        {
            RV.PrevGainL = TargetGainL;
            RV.PrevGainR = TargetGainR;
            RV.PrevRefGain = TargetRefGain;
            RV.bJustSnapped = false;
        }

        const float StepGainL = (TargetGainL - RV.PrevGainL) * InvCount;
        const float StepGainR = (TargetGainR - RV.PrevGainR) * InvCount;
        const float StepRefGain = (TargetRefGain - RV.PrevRefGain) * InvCount;
        float GainL = RV.PrevGainL;
        float GainR = RV.PrevGainR;
        float RefGain = RV.PrevRefGain;
        RV.PrevGainL = TargetGainL;
        RV.PrevGainR = TargetGainR;
        RV.PrevRefGain = TargetRefGain;

        const float Moving = Unit(RV.SpeedKph * RS::MovingKphScale);
        const float SpeedNorm = Unit(RV.SpeedKph / RS::RefSpeedKph);

        if (bHero)
        {
            const float ScrubAmt = FMath::SmoothStep(RS::RivalScrubLo, RS::RivalScrubHi, RV.TireScrub);
            const float SquealAmt = FMath::SmoothStep(RS::RivalSquealLo, RS::RivalSquealHi, RV.TireScrub);
            const float RivalTireGain = Moving * (ScrubAmt * RS::RivalScrubGain + SquealAmt * RS::RivalSquealGain) * State.Tires;
            const double TireStep = double(FMath::Clamp(RS::RivalTireStepBase + RS::RivalTireStepSpd * SpeedNorm + RS::RivalTireStepScrub * RV.TireScrub, RS::RivalTireStepMin, RS::RivalTireStepMax) * RV.Doppler * RateScale);
            const float KerbGain = Moving * Unit(RV.Kerb) * (RS::RivalKerbBase + RS::RivalKerbSpd * SpeedNorm) * RS::RivalKerbGain * State.Tires;
            const double KerbStep = double(FMath::Clamp(RV.SpeedKph / RS::RivalKerbDivKph, RS::RivalKerbStepMin, RS::RivalKerbStepMax) * RV.Doppler * RateScale);

            float WakeDirectivity = 1.f;
            float SprayDistGate = 0.f;
            float RivalSprayGain = 0.f;
            float SprayHpCoef = 0.f;
            float PuddleBurstDecay = 1.f;
            bool bRunRivalSpray = false;
            if ((RV.WetSpray > RS::SprayMinActive || RV.PuddleBurstEnv > RS::OneShotGainMin) && RV.DistanceM <= PA::SprayMaxDistM)
            {
                SprayDistGate = 1.f - FMath::SmoothStep(PA::SprayFadeStartM, PA::SprayMaxDistM, RV.DistanceM);
                if (SprayDistGate > PS::WallSlapGainEps)
                {
                    WakeDirectivity = RS::SprayWakeBase + RS::SprayWakeRear * Unit(RV.ExhaustDot);
                    const float RivSpeedSq = SpeedNorm * SpeedNorm;
                    const float RivSpraySpeed = RivSpeedSq / (1.f + RS::SpraySpeedCurveDenom * RivSpeedSq);
                    if (RV.WetSpray > RS::SprayMinActive)
                    {
                        RivalSprayGain = Moving * RV.WetSpray * (RS::SprayGainBase + RS::SprayGainSpan * RivSpraySpeed) * WakeDirectivity * SprayDistGate * RS::SprayMasterGain;
                    }
                    const float RivalPuddleGain = (RV.PuddleBurstEnv > RS::OneShotGainMin)
                        ? (RV.PuddleBurstEnv * WakeDirectivity * SprayDistGate * RS::PuddleMasterGain)
                        : 0.f;
                    bRunRivalSpray = (RivalSprayGain > PS::SnapActiveEps || RivalPuddleGain > PS::SnapActiveEps);
                }
            }
            if (bRunRivalSpray)
            {
                SprayHpCoef = ComputeOnePoleLpCoef(Rate, PA::SprayHpHz);
                PuddleBurstDecay = FMath::Exp(-Dt / PA::PuddleBurstDecaySec);
                const float SprayHz = FMath::Clamp((PA::SprayBaseHz + PA::SpraySpeedHzSpan * SpeedNorm) * RV.Doppler, 1200.f, 5500.f);
                if (FMath::Abs(SprayHz - RV.LastSprayHz) > RS::SprayRetuneDeltaHz || RV.LastSprayHz <= 0.f)
                {
                    RV.SprayBp.Tune(Rate, SprayHz, PA::SprayQ);
                    RV.LastSprayHz = SprayHz;
                }
            }
            else if (RV.PuddleBurstEnv > 0.f)
            {
                RV.PuddleBurstEnv *= FMath::Exp(-SubDt / PA::PuddleBurstDecaySec);
                if (RV.PuddleBurstEnv < PS::SnapActiveEps) RV.PuddleBurstEnv = 0.f;
            }

            if (IsGt3IceProfile(RV.Profile))
            {
                const FEngineAudioProfile& EngProf = GetEngineAudioProfile(RV.Profile);
                const float Rpm = FMath::Clamp(RV.Rpm, EngProf.MinRpm, EngProf.MaxRpm);
                const float Rev = Unit((Rpm - EngProf.RevBaseRpm) / FMath::Max(EngProf.RevSpanRpm, 1.f));
                const float CutMul = 1.f - EngProf.ShiftCutDepth * RV.Cut;
                const float IdleFloor = EngProf.IdleFloorBase + EngProf.IdleFloorRise * FMath::SmoothStep(EngProf.MinRpm, PS::IdleSmoothHiRpm, Rpm);
                const float RpmBuild = EngProf.RpmBuildBase + EngProf.RpmBuildScale * FMath::Pow(Rev, EngProf.RpmBuildExp);
                const float LoadBoost = EngProf.LoadBoostBase + EngProf.LoadBoostScale * RV.LoadSmooth;
                const float EngGain = (IdleFloor + RpmBuild * LoadBoost) * EngProf.MasterEngineGain;

                // Audio 3.0 Wave 3.0B Pillar 4 & 6: Expand ALL 4 closest Hero rivals (bHero) to full per-cylinder
                // waveguide + ADAA1, unified with procedural Helmholtz intake and waveguide-native backfire tap!
                const float NoseFactor = Unit(-RV.ExhaustDot);
                const float RearFactor = Unit(RV.ExhaustDot);
                const float LayoutIntakeScale = (RV.Profile == EVehicleProfile::GT3_Flat6) ? 0.34f
                    : ((RV.Profile == EVehicleProfile::GT3_V8_AMG) ? 0.24f
                    : (EngProf.bTurbocharged ? 0.65f : 0.42f));
                const float RivIntakeGain = (NoseFactor > PS::DriveZoneOffset)
                    ? ((RS::RivalIntakeNoseBase + RS::RivalIntakeNoseSpan * NoseFactor) * LayoutIntakeScale * (PS::SnapBaseAmp + PS::SnapSpanAmp * RV.Throttle) * EngGain * CutMul)
                    : 0.f;

                float WaveMono[SubBlockMax];
                float WaveBfTap[SubBlockMax] = {};
                const bool bWantRivBfTap = (bZoneReflective && ZoneDistGate > 0.f)
                    && (RV.Waveguide.RelightSubEnv > 0.001f || RV.Waveguide.RelightCrackEnv > 0.001f);
                RV.Waveguide.RenderHeroRivalSubBlock(
                    RV.Profile, Rate, Rpm, EngProf.RevBaseRpm, EngProf.RevBaseRpm + EngProf.RevSpanRpm,
                    RV.LoadSmooth, RV.Overrun, CutMul, RV.Detune * RV.Doppler, WaveMono, Count,
                    RivIntakeGain, bWantRivBfTap ? WaveBfTap : nullptr);
                const double RivCrankInc720 = 0.5 * (double(Rpm) / 60.0) * double(Dt) * double(RV.Detune * RV.Doppler);

                FFormantBand SigF0, SigF1;
                float RearMakeup = 1.f;
                GetRivalSignatureFormants(RV.Profile, SigF0, SigF1, RearMakeup);
                if (RV.LastFilterProfile != RV.Profile
                    || FMath::Abs(RearFactor - RV.LastRearFactor) > 0.04f
                    || FMath::Abs(NoseFactor - RV.LastNoseFactor) > 0.04f)
                {
                    if (RV.LastFilterProfile != RV.Profile)
                    {
                        RV.ExhaustFormant0.Reset();
                        RV.ExhaustFormant1.Reset();
                        RV.NoseLp.Reset();
                    }
                    const float FormantScale = PA::RivalFormantBaseScale + PA::RivalFormantRearScale * RearFactor;
                    RV.ExhaustFormant0.SetPeaking(Rate, SigF0.Hz, SigF0.Q, SigF0.GainDb * FormantScale);
                    RV.ExhaustFormant1.SetPeaking(Rate, SigF1.Hz, SigF1.Q, SigF1.GainDb * FormantScale);
                    if (NoseFactor > PS::DriveZoneOffset)
                    {
                        const float ClosedHz = EngProf.bTurbocharged ? PA::RivalNoseLpClosedHz : PA::RivalNoseLpClosedNaHz;
                        RV.NoseLp.SetLowPass(Rate, FMath::Lerp(PA::RivalNoseLpOpenHz, ClosedHz, NoseFactor), PS::ButterworthQ);
                    }
                    else
                        RV.NoseLp.SetBypass();
                    RV.LastFilterProfile = RV.Profile;
                    RV.LastRearFactor = RearFactor;
                    RV.LastNoseFactor = NoseFactor;
                }
                const float TailpipeOrientScale = (1.f - PA::RivalNoseAttenMax * NoseFactor) * FMath::Lerp(1.f, RearMakeup, RearFactor);

                // Audio 3.0 Wave 3.0B Pillar 6: Waveguide-native twin-turbo compressor spool & surge on Hero TT rivals.
                const float TurboOrientScale = 1.0f + RS::RivalTurboNoseBoost * NoseFactor - RS::RivalTurboRearCut * RearFactor;
                const float RivTurboGain = (EngProf.bTurbocharged && RV.TurboBoost > PS::DriveZoneOffset)
                    ? (FMath::SmoothStep(0.08f, PS::LashMonoNegScale, RV.TurboBoost) * (PTA::OverrunHollowMixScale + PS::BloomOverrunCut * RV.LoadSmooth)
                        * EngProf.TurboSpoolGain * RS::RivalTurboGainScale * TurboOrientScale * CutMul)
                    : 0.f;
                const bool bUseRivTurboWave = EngProf.bTurbocharged && (RivTurboGain > 0.002f || RV.Waveguide.GetTurboSurgeEnv() > 0.002f);
                float RivTurboBuf[SubBlockMax] = {};
                if (bUseRivTurboWave)
                {
                    RV.Waveguide.TurboUnit.RenderHeroRivalMono(
                        RV.Profile, Rate, Rev, RV.TurboBoost, RivTurboGain,
                        EngProf.TurboFlutterGain * TurboOrientScale, RV.Detune * RV.Doppler,
                        RV.SprayRng, RivTurboBuf, Count);
                }

                // Audio 2.1 Pillar C: Procedural Hero rival straight-cut tooth-mesh resonator (660-1,620 Hz),
                // replacing legacy shrill gearbox WAV loop for cleaner GT7/ACC pack fidelity.
                float RivGbHz0 = 860.f;
                float RivGbHz1 = 1280.f;
                float RivGbGain = 0.f;
                float RivCloseCrackleGain = 0.f;
                if (RV.DistanceM < PTA::RivalCloseLayerMaxDistM)
                {
                    const float CloseProx = 1.f - FMath::SmoothStep(PTA::RivalCloseLayerFadeStartM, PTA::RivalCloseLayerMaxDistM, RV.DistanceM);
                    if (RV.Gear > 0 && RV.SpeedKph > RS::RivalGbMinKph)
                    {
                        const float RivGbNorm = Unit(RV.SpeedKph / RS::RivalGbRefKph);
                        RivGbHz0 = FMath::Clamp((660.f + 920.f * RivGbNorm) * EngProf.GearboxFinalBasePitch * RV.Detune * RV.Doppler, 520.f, 1850.f);
                        RivGbHz1 = FMath::Clamp(RivGbHz0 * 1.498f, 760.f, 2650.f);
                        RV.GbMeshBp.Tune(Rate, FMath::Clamp(RivGbHz0 * 1.18f, 650.f, 2200.f), 2.1f);
                        RivGbGain = CloseProx * PTA::RivalCloseGearboxGain * 0.42f * EngProf.GearboxGainScale
                            * (PS::IntakeMixBase + PS::BfZoneHoodScale * FMath::Max(RV.LoadSmooth, RV.Overrun * 0.75f))
                            * (CutMul * CutMul);
                    }
                    if (RV.Overrun > PS::ShiftEdgeCutOff && RV.Throttle < PS::GbClutchFloor)
                    {
                        if (RV.LastCloseCrackleProfile != RV.Profile)
                        {
                            const PTA::FThermalCrackleSpec CSpec = PTA::GetThermalCrackleSpec(RV.Profile);
                            RV.CloseCrackleBp.Tune(Rate, CSpec.CenterHz, CSpec.Q);
                            RV.LastCloseCrackleProfile = RV.Profile;
                        }
                        if (RV.SprayRng.NextUnit() < FMath::Clamp(PTA::RivalCloseCrackleRateHz * SubDt * RV.Overrun, 0.f, PS::SnapRevSpan))
                        {
                            RV.CloseOverrunCrackleEnv = FMath::Max(RV.CloseOverrunCrackleEnv, PS::SnapRevSpan + PS::SnapRevBase * RV.SprayRng.NextUnit());
                        }
                    }
                    RV.CloseOverrunCrackleEnv *= FMath::Exp(-SubDt / PTA::RivalCloseCrackleDecayS);
                    if (RV.CloseOverrunCrackleEnv < PS::SnapActiveEps) RV.CloseOverrunCrackleEnv = 0.f;
                    RivCloseCrackleGain = RV.CloseOverrunCrackleEnv * CloseProx * PTA::RivalCloseOverrunGain
                        * (PS::SnapRevSpan + PS::SnapRevBase * RearFactor);
                }
                else
                {
                    RV.CloseOverrunCrackleEnv = 0.f;
                }

                const bool bHasRivMech = (RV.MechClickTimerS > 0.f && FMath::Abs(RV.MechClickSignedGain) > RS::OneShotGainMin);
                const float RivMechLpCoef = ComputeOnePoleLpCoef(Rate, RS::RivalMechLpHz);
                const float TransWallSendBonus = (bZoneReflective && ZoneDistGate > 0.f)
                    ? (ZoneWallRefSend * PA::RivalZoneTransWallMult) : 0.f;
                bool bHasAnyOneShot = false;
                for (int32 K = 0; K < MaxRivalOneShots; ++K)
                {
                    if (RV.OneShots[K].bActive && RV.OneShots[K].Sample) { bHasAnyOneShot = true; break; }
                }
                const bool bHasStealFade = (RV.StealFadeTime > 0.f);
                const bool bHasAnyTrans = (bHasRivMech || bHasAnyOneShot || bHasStealFade || bWantRivBfTap);

                const bool bUseRivNoseLp = !RV.NoseLp.bBypass;
                const bool bUseRivGb = (RivGbGain > 0.002f);
                const float RivGbStep0 = RivGbHz0 * Dt;
                const float RivGbStep1 = RivGbHz1 * Dt;
                const bool bUseRivCrackle = (RivCloseCrackleGain > 0.002f);
                const bool bUseRivTire = (RivalTireGain > 0.002f);
                const bool bUseRivKerb = (KerbGain > 0.002f);

                // Audio 3.0 Wave 3.0B Pillar 5: Close Hero rival (< 45 m) cast-iron brake squeal, lockup howl & off-track spray.
                namespace RSA = RivalSurfaceAcoustics;
                float RivBrkSqGain = 0.f, RivLockGain = 0.f, RivOffGain = 0.f;
                if (RV.DistanceM < RSA::MaxDistM && (RV.BrakeSqueal > RSA::ActiveEps || RV.Lockup > RSA::ActiveEps || RV.OffTrackSpray > RSA::ActiveEps))
                {
                    const float SurfDistW = 1.f - FMath::SmoothStep(RSA::FadeStartDistM, RSA::MaxDistM, RV.DistanceM);
                    if (!RV.bRivSurfFiltersInit)
                    {
                        RV.RivBrakeSqBp.Tune(Rate, RSA::BrakeSquealBaseHz + RSA::BrakeSquealSpanHz * 0.35f, RSA::BrakeSquealQ);
                        RV.RivLockBp.Tune(Rate, RSA::LockupHowlBaseHz + RSA::LockupHowlSpanHz * 0.45f, RSA::LockupHowlQ);
                        RV.RivOffTrackBp.Tune(Rate, RSA::OffTrackSprayHz, RSA::OffTrackSprayQ);
                        RV.bRivSurfFiltersInit = true;
                    }
                    RivBrkSqGain = Moving * RV.BrakeSqueal * SurfDistW * RSA::BrakeSquealGain * State.Brakes;
                    RivLockGain  = Moving * RV.Lockup * SurfDistW * RSA::LockupHowlGain * State.Tires;
                    RivOffGain   = Moving * RV.OffTrackSpray * SurfDistW * RSA::OffTrackSprayGain * State.Tires;
                }
                const bool bUseRivSurfCues = (RivBrkSqGain > 0.002f || RivLockGain > 0.002f || RivOffGain > 0.002f);

                // Audio 2.0 Wave 2.0-A Pillar III + Audio 3.0B Pillar 4:
                // Door-to-Door (< 6.0 m) proximity low-end pressure + extended (< 18 m) far-ear ILD head shadow
                // + analytical front/back & elevation binaural pinna EQ (mono-safe pre-ITD -> 0 dB mono cancellation!).
                namespace D2D = DoorToDoorAcoustics;
                namespace BP = BinauralPinnaAcoustics;
                float D2DProx = 0.f;
                float IldAtten = 0.f;
                float IldLpCoef = 0.f;
                if (RV.DistanceM < D2D::MaxDistM)
                {
                    const float DistProx = 1.f - FMath::SmoothStep(D2D::FullDistM, D2D::MaxDistM, RV.DistanceM);
                    const float SideGate = 1.f - FMath::SmoothStep(D2D::SideBySideFrontDotMax, D2D::SideBySideFrontDotFade, FMath::Abs(RV.FrontDot));
                    D2DProx = DistProx * SideGate;
                    if (D2DProx > 0.01f)
                    {
                        const float TargetBoostDb = FMath::Lerp(D2D::NearLowBoostMinDb, D2D::NearLowBoostMaxDb, DistProx) * SideGate;
                        if (FMath::Abs(TargetBoostDb - RV.LastNearLowBoostDb) > 0.08f)
                        {
                            RV.NearLowShelf.SetPeaking(Rate, D2D::NearLowBandHz, D2D::NearLowBandQ, TargetBoostDb);
                            RV.LastNearLowBoostDb = TargetBoostDb;
                        }
                        const float PanMag = FMath::SmoothStep(D2D::IldMinPanAbs, 0.90f, FMath::Abs(RV.Pan));
                        IldAtten = D2DProx * PanMag * D2D::IldMaxFarEarAtten;
                    }
                    else if (!RV.NearLowShelf.bBypass)
                    {
                        RV.NearLowShelf.SetBypass();
                        RV.LastNearLowBoostDb = 0.f;
                    }
                }
                else if (!RV.NearLowShelf.bBypass)
                {
                    RV.NearLowShelf.SetBypass();
                    RV.LastNearLowBoostDb = 0.f;
                }
                if (RV.DistanceM < BP::IldExtendedMaxDistM)
                {
                    const float ExtProx = 1.f - FMath::SmoothStep(D2D::MaxDistM, BP::IldExtendedMaxDistM, RV.DistanceM);
                    const float PanMag = FMath::SmoothStep(D2D::IldMinPanAbs, 0.90f, FMath::Abs(RV.Pan));
                    IldAtten = FMath::Max(IldAtten, ExtProx * PanMag * BP::IldExtendedAtten);
                }
                if (IldAtten > 0.004f)
                {
                    if (bSpeakerMode) IldAtten *= 0.35f; // Speaker-safe subtle cross-shadow without headphone coloration
                    IldLpCoef = ComputeOnePoleLpCoef(Rate, D2D::IldHeadShadowHz);
                }
                else
                    RV.IldFarEarLp = 0.f;

                // Analytical Binaural Pinna EQ (front/back + elevation cues, bypassed beyond 48 m).
                // In Stereo Speakers mode, bypass narrow 6.5 kHz PinnaNotchBq and soften PinnaShelfBq to avoid
                // acoustic room-crosstalk comb filtering!
                const float PinnaDistW = (RV.DistanceM < BP::ActiveMaxDistM)
                    ? (1.f - FMath::SmoothStep(BP::FadeStartDistM, BP::ActiveMaxDistM, RV.DistanceM))
                    : 0.f;
                const float EffPinnaDistW = bSpeakerMode ? (PinnaDistW * 0.35f) : PinnaDistW;
                if (PinnaDistW > 0.02f)
                {
                    if (FMath::Abs(RV.FrontDot - RV.LastPinnaFront) > BP::RetuneDotThresh
                        || FMath::Abs(RV.ElevationDot - RV.LastPinnaElev) > BP::RetuneDotThresh
                        || FMath::Abs(EffPinnaDistW - RV.LastPinnaDistW) > 0.06f
                        || (bSpeakerMode && !RV.PinnaNotchBq.bBypass))
                    {
                        const float FrontW = Unit(RV.FrontDot);
                        const float RearW  = Unit(-RV.FrontDot);
                        const float UpW    = Unit(RV.ElevationDot);
                        const float DownW  = Unit(-RV.ElevationDot);
                        const float ShelfHz = FMath::Lerp(BP::RearShadowShelfHz, BP::FrontConchaHz, 0.5f * (RV.FrontDot + 1.f));
                        const float ShelfDb = (FrontW * BP::FrontConchaGainDb + RearW * BP::RearShadowDipDb - UpW * 1.8f) * EffPinnaDistW;
                        RV.PinnaShelfBq.SetPeaking(Rate, ShelfHz, BP::PinnaShelfQ, ShelfDb);

                        if (bSpeakerMode)
                        {
                            RV.PinnaNotchBq.SetBypass();
                        }
                        else
                        {
                            float NotchHz = BP::HorizNotchHz;
                            float NotchDb = (FrontW * BP::FrontNotchLiftDb + RearW * BP::RearNotchDipDb) * PinnaDistW;
                            if (UpW > 0.12f)
                            {
                                NotchHz = FMath::Lerp(BP::HorizNotchHz, BP::ElevOverheadPeakHz, UpW);
                                NotchDb = FMath::Lerp(NotchDb, BP::ElevOverheadGainDb * PinnaDistW, UpW);
                            }
                            else if (DownW > 0.12f)
                            {
                                NotchHz = FMath::Lerp(BP::HorizNotchHz, BP::ElevBelowNotchHz, DownW);
                                NotchDb += BP::ElevBelowDipDb * DownW * PinnaDistW;
                            }
                            RV.PinnaNotchBq.SetPeaking(Rate, NotchHz, BP::PinnaNotchQ, NotchDb);
                        }
                        RV.LastPinnaFront = RV.FrontDot;
                        RV.LastPinnaElev = RV.ElevationDot;
                        RV.LastPinnaDistW = EffPinnaDistW;
                    }
                }
                else if (!RV.PinnaShelfBq.bBypass || !RV.PinnaNotchBq.bBypass)
                {
                    RV.PinnaShelfBq.SetBypass();
                    RV.PinnaNotchBq.SetBypass();
                    RV.LastPinnaDistW = 0.f;
                }
                const bool bUseNearLow = !RV.NearLowShelf.bBypass;
                const bool bUseIldShadow = (IldAtten > 0.004f);

                // Audio 4.0 Wave 4.0A: Per-Hero-rival local trackside wall slapback (slots 0-3, static POD ring,
                // 0-cost bypassed when WallDistM >= 10 m and GainSmooth < 1e-4f -> 0 regression on open track).
                const bool bHeroWallSlot = (V < MaxHeroRivals);
                FHeroWallSlapDsp* WallSlap = bHeroWallSlot ? &HeroWallSlap[V] : nullptr;
                bool bRunHeroWallSlap = false;
                float WallSlapGainL = 0.f, WallSlapGainR = 0.f;
                float WallSlapDelayStart = 240.f, WallSlapDelayStep = 0.f;
                float WallSlapLpCoef = 0.f;
                if (WallSlap)
                {
                    const bool bRivalNearWall = (RV.WallDistM < 10.f && RV.DistanceM < 55.f);
                    const float TargetWallGain = bRivalNearWall
                        ? (FMath::Pow(Unit(1.f - RV.WallDistM / 10.f), 1.35f)
                            * (1.f - FMath::SmoothStep(24.f, 55.f, RV.DistanceM))
                            * 0.24f * Sp.SpatialGain * RV.SlotEnv * FMath::Lerp(1.f, 0.55f, HoodTrim))
                        : 0.f;
                    const float PrevDelay = WallSlap->DelaySmp;
                    WallSlap->GainSmooth += SubSpatial * (TargetWallGain - WallSlap->GainSmooth);
                    if (bRivalNearWall)
                    {
                        const float TargetDelay = FMath::Clamp(
                            (2.f * RV.WallDistM / PA::SpeedOfSoundMps) * Rate,
                            24.f, float(FHeroWallSlapDsp::RingSize - 8));
                        WallSlap->DelaySmp = WallSlap->bDirty
                            ? (WallSlap->DelaySmp + SubSpatial * (TargetDelay - WallSlap->DelaySmp))
                            : TargetDelay;
                        WallSlap->bDirty = true;
                    }
                    if (WallSlap->GainSmooth > 1e-4f || TargetWallGain > 1e-4f)
                    {
                        bRunHeroWallSlap = true;
                        WallSlapDelayStart = PrevDelay;
                        WallSlapDelayStep = (WallSlap->DelaySmp - PrevDelay) * InvCount;
                        WallSlapLpCoef = ComputeOnePoleLpCoef(Rate, 3800.f);
                        const float WTheta = (FMath::Clamp(RV.WallPan, -1.f, 1.f) * 0.85f + 1.f) * PS::QuarterPi;
                        WallSlapGainL = WallSlap->GainSmooth * FMath::Cos(WTheta) * PS::Sqrt2;
                        WallSlapGainR = WallSlap->GainSmooth * FMath::Sin(WTheta) * PS::Sqrt2;
                    }
                    else if (WallSlap->bDirty)
                    {
                        WallSlap->Reset();
                    }
                }

                // Audio 3.0 Pillar 1 & 4: Hoist Hero rival formants + nose LP + analytical pinna EQ into register-resident blocks.
                RV.ExhaustFormant0.ProcessBlock(WaveMono, Count);
                RV.ExhaustFormant1.ProcessBlock(WaveMono, Count);
                if (bUseRivNoseLp) RV.NoseLp.ProcessBlock(WaveMono, Count);
                if (!RV.PinnaShelfBq.bBypass) RV.PinnaShelfBq.ProcessBlock(WaveMono, Count);
                if (!RV.PinnaNotchBq.bBypass) RV.PinnaNotchBq.ProcessBlock(WaveMono, Count);

                for (int32 I = 0; I < Count; ++I)
                {
                    GainL += StepGainL;
                    GainR += StepGainR;
                    RefGain += StepRefGain;

                    float ContMono = WaveMono[I] * TailpipeOrientScale;
                    if (bUseRivTurboWave)
                        ContMono += RivTurboBuf[I];
                    if (bUseRivGb)
                    {
                        RV.GbPhase0 += RivGbStep0; if (RV.GbPhase0 >= 1.f) RV.GbPhase0 -= 1.f;
                        RV.GbPhase1 += RivGbStep1; if (RV.GbPhase1 >= 1.f) RV.GbPhase1 -= 1.f;
                        const float MeshExc = 0.65f * GSineLut2048.Table[uint32(RV.GbPhase0 * 2048.f) & 2047u]
                            + 0.35f * GSineLut2048.Table[uint32(RV.GbPhase1 * 2048.f) & 2047u]
                            + 0.14f * RV.SprayRng.NextSigned();
                        ContMono += RV.GbMeshBp.Tick(MeshExc) * RivGbGain;
                    }
                    if (bUseRivCrackle)
                        ContMono += FastTanh(RV.CloseCrackleBp.Tick(RV.SprayRng.NextSigned()) * 2.0f) * RivCloseCrackleGain;
                    if (bUseRivSurfCues)
                    {
                        const float SurfNz = RV.SprayRng.NextSigned();
                        if (RivBrkSqGain > 0.002f) ContMono += FastTanh(RV.RivBrakeSqBp.Tick(SurfNz * 1.8f)) * RivBrkSqGain;
                        if (RivLockGain > 0.002f)  ContMono += FastTanh(RV.RivLockBp.Tick(SurfNz * 1.6f)) * RivLockGain;
                        if (RivOffGain > 0.002f)   ContMono += RV.RivOffTrackBp.Tick(SurfNz) * RivOffGain;
                    }

                    // Audio 1.2 Pillar 1 + Audio 3.0B Pillar 6: Parallel Hero transient priority channel
                    // (shift barks, waveguide backfire tap, mech slams) bypasses continuous pack normalization
                    // & gets boosted wall slapback reflections!
                    float TransMono = bWantRivBfTap ? (WaveBfTap[I] * 0.85f) : 0.f;
                    if (bHasAnyTrans)
                    {
                        if (bHasRivMech && RV.MechClickTimerS > 0.f)
                        {
                            const bool bDogLock = (RV.MechClickSignedGain > 0.f);
                            const float Dur = bDogLock ? RS::RivalMechDurLockSec : RS::RivalMechDurClickSec;
                            const float T = RV.MechClickTimerS;
                            if (T >= Dur)
                            {
                                RV.MechClickTimerS = 0.f;
                                RV.MechClickSignedGain = 0.f;
                            }
                            else
                            {
                                RV.MechClickTimerS += Dt;
                                const float Atk = (T < RS::RivalMechAtkSec) ? (T * RS::RivalMechAtkInv) : 1.f;
                                const float Tail = Unit((Dur - T) / RS::RivalMechTailSec);
                                const float Nz = Rng.NextSigned();
                                RV.MechClickLp += RivMechLpCoef * (Nz - RV.MechClickLp);
                                const float LoKnock = RV.MechClickLp * FMath::Exp(-RS::RivalMechLoDecay * T) * (bDogLock ? RS::RivalTurboNoseBoost : PS::SnapRevBase);
                                const float HiClick = (Nz - RV.MechClickLp) * FMath::Exp(-RS::RivalMechHiDecay * T) * (bDogLock ? PS::SnapRevSpan : PS::DownBlipPriority);
                                TransMono += (LoKnock + HiClick) * Atk * Tail * FMath::Abs(RV.MechClickSignedGain) * RS::RivalMechGainScale;
                            }
                        }

                        if (bHasAnyOneShot)
                        {
                            for (int32 K = 0; K < MaxRivalOneShots; ++K)
                            {
                                FRivalOneShot& OS = RV.OneShots[K];
                                if (!OS.bActive || !OS.Sample) continue;
                                const FSample& S = *OS.Sample;
                                const int32 Idx = int32(OS.Cursor);
                                if (Idx >= S.NumFrames - 1) { OS.bActive = false; OS.LastOut = 0.f; continue; }
                                const float U = FMath::Clamp(OS.Time / RS::OneShotAttackSec, 0.f, 1.f);
                                const float Attack = (U < 1.f) ? (0.5f * (1.f - FMath::Cos(UE_PI * U))) : 1.f;
                                const float Frac = float(OS.Cursor - double(Idx));
                                const float SampleOut = (S.Left[Idx] + Frac * (S.Left[Idx + 1] - S.Left[Idx])) * OS.Gain * Attack;
                                TransMono += SampleOut;
                                OS.LastOut = SampleOut;
                                OS.Cursor += double(OS.Pitch) * (double(S.SampleRate) / double(Rate));
                                OS.Time += Dt;
                            }
                        }
                        if (bHasStealFade && RV.StealFadeTime > 0.f)
                        {
                            const float U = FMath::Clamp(1.f - (RV.StealFadeTime / RS::StealFadeSec), 0.f, 1.f);
                            TransMono += RV.StealFadeOut * 0.5f * (1.f + FMath::Cos(UE_PI * U));
                            RV.StealFadeTime = FMath::Max(0.f, RV.StealFadeTime - Dt);
                        }
                    }
                    if (bUseRivTire)
                        ContMono += SampleLoopLinearChannel(Bank->TrackTireSqueal, 0, RV.SquealPos, TireStep) * RivalTireGain;
                    if (bUseRivKerb)
                        ContMono += SampleLoopLinearChannel(Bank->TrackKerbRumble, 0, RV.KerbPos, KerbStep) * KerbGain;
                    if (bRunRivalSpray)
                    {
                        const float SprayNz = RV.SprayRng.NextSigned();
                        RV.SprayHpLp += SprayHpCoef * (SprayNz - RV.SprayHpLp);
                        const float SprayHp = SprayNz - RV.SprayHpLp;
                        const float SprayFilt = RV.SprayBp.Tick(SprayHp);
                        ContMono += SprayFilt * (RivalSprayGain + RV.PuddleBurstEnv * WakeDirectivity * SprayDistGate * 0.42f);
                        if (RV.PuddleBurstEnv > 0.f)
                        {
                            RV.PuddleBurstEnv *= PuddleBurstDecay;
                            if (RV.PuddleBurstEnv < 0.001f) RV.PuddleBurstEnv = 0.f;
                        }
                    }

                    float SumMono = ContMono * ContPackGain + TransMono * TransPackGain;
                    if (bUseNearLow) SumMono = RV.NearLowShelf.Process(SumMono);
                    RV.AirLp += AirCoef * (SumMono - RV.AirLp);
                    if (bUseTwoPoleAa) RV.AirLp2 += AirCoef * (RV.AirLp - RV.AirLp2);
                    else RV.AirLp2 = RV.AirLp;
                    const float Filt = RV.AirLp2;
                    float ItdL = Filt, ItdR = Filt;
                    if (!bSpeakerMode)
                    {
                        RV.Itd.Process(Filt, Sp.ItdDelaySamples, Sp.bDelayLeft, ItdL, ItdR);
                    }
                    if (bUseIldShadow)
                    {
                        float& FarEar = Sp.bDelayLeft ? ItdL : ItdR;
                        RV.IldFarEarLp += IldLpCoef * (FarEar - RV.IldFarEarLp);
                        FarEar -= (FarEar - RV.IldFarEarLp) * IldAtten;
                    }

                    if (bRunHeroWallSlap)
                    {
                        WaveMono[I] = Filt;
                    }

                    OutL[I] += ItdL * GainL;
                    OutR[I] += ItdR * GainR;
                    const float RevSig = Filt * RefGain + (bHasAnyTrans ? (TransMono * TransPackGain * TransWallSendBonus) : 0.f);
                    RevSendBufL[I] += RevSig * RevPanL;
                    RevSendBufR[I] += RevSig * RevPanR;
                }
                if (bRunHeroWallSlap && WallSlap)
                {
                    float* RESTRICT WRing = WallSlap->Ring;
                    int32 WCur = WallSlap->Cursor;
                    float DampLp = WallSlap->DampLp;
                    float CurD = FMath::Clamp(WallSlapDelayStart, 24.f, float(FHeroWallSlapDsp::RingSize - 4));
                    for (int32 I = 0; I < Count; ++I)
                    {
                        CurD += WallSlapDelayStep;
                        const int32 D0 = int32(CurD);
                        const float Frac = CurD - float(D0);
                        WRing[WCur] = WaveMono[I];
                        const float S0 = WRing[(WCur - D0) & FHeroWallSlapDsp::RingMask];
                        const float RawTap = S0 + Frac * (WRing[(WCur - D0 - 1) & FHeroWallSlapDsp::RingMask] - S0);
                        WCur = (WCur + 1) & FHeroWallSlapDsp::RingMask;
                        DampLp += WallSlapLpCoef * (RawTap - DampLp);
                        OutL[I] += DampLp * WallSlapGainL;
                        OutR[I] += DampLp * WallSlapGainR;
                    }
                    WallSlap->Cursor = WCur;
                    WallSlap->DampLp = DampLp;
                }
                // Advance 64-bit crank-phase integrator cleanly across sub-blocks (strictly GT3 ICE).
                RV.Gt3CrankPhase720 += RivCrankInc720 * double(Count);
                RV.Gt3CrankPhase720 -= FMath::FloorToDouble(RV.Gt3CrankPhase720);
            }
            else
            {
                const float MotorNorm = Unit(RV.MotorRpm / RS::EvRefMotorRpm);
                const double LowStep = double(FMath::Clamp(RS::RivalEvLowStepBase + RS::RivalEvLowStepSpan * FMath::Pow(MotorNorm, RS::RivalEvLowStepExp), RS::RivalEvLowStepMin, RS::RivalEvLowStepMax) * PitchMul);
                const double HiStepBase = double(FMath::Clamp(RS::RivalEvHiStepBase + RS::RivalEvHiStepSpan * FMath::Pow(MotorNorm, RS::RivalEvHiStepExp), RS::RivalEvHiStepMin, RS::RivalEvHiStepMax) * PitchMul);
                const double RgStep = double(FMath::Clamp(RS::RivalEvRgStepBase + RS::RivalEvRgStepSpan * MotorNorm, RS::RivalEvRgStepMin, RS::RivalEvRgStepMax) * PitchMul);
                const float EvNose = Unit(-RV.ExhaustDot);
                const float EvRear = Unit(RV.ExhaustDot);
                const float LowPresence = FMath::Max(Unit(RV.SpeedKph / 6.f), Unit(RV.MotorRpm / 3500.f) * 0.75f)
                    * (1.f - PS::SnapRevSpan * FMath::SmoothStep(PS::SnapRevBase, PS::LashMonoNegScale, MotorNorm));
                const float LowGain = (PS::OddEvenTiltScale + PS::BloomOverrunCut * LowPresence) * (PS::SnapRevBase + PS::SnapRevSpan * FMath::Max(RV.MotorLoad, RV.RegenLoad))
                    * (1.f - RS::RivalMidNoseAtten * EvNose + PS::LegacyPopCooldownBase * EvRear);
                const float HiGain = FMath::SmoothStep(0.04f, PS::SnapBaseAmp, MotorNorm) * (PS::TurboCutScale + 1.26f * MotorNorm) * (PS::DogLockDnGain + PS::ThroatClutchFloor * RV.MotorLoad)
                    * (1.f + PS::CoastQuietDepth * EvNose - PS::LegacyPopPitchJitter * EvRear);
                const float RgGain = RV.RegenLoad * Unit(RV.SpeedKph / PS::WallSlapMaxDistClampM) * (PS::GbLoadSpan + PS::LimiterPopGainLo * MotorNorm);
                const float EvSpreadDepth = RS::RivalEvSpreadDepth * FMath::SmoothStep(PS::EvBeatStartNorm, PS::EvBeatFullNorm, MotorNorm);
                const float EvSpreadStep = 2.f * UE_PI * RS::RivalEvSpreadHz * Dt;

                for (int32 I = 0; I < Count; ++I)
                {
                    GainL += StepGainL;
                    GainR += StepGainR;
                    RefGain += StepRefGain;

                    RV.EvSpreadPhase += EvSpreadStep;
                    if (RV.EvSpreadPhase > 2.f * UE_PI) RV.EvSpreadPhase -= 2.f * UE_PI;
                    const double HiStep = HiStepBase * (1.0 + double(EvSpreadDepth * FMath::Sin(RV.EvSpreadPhase)));

                    float Mono = SampleLoopAntiAliasedMono(Bank->EvInverterLow, RV.EvLowPos, LowStep) * LowGain;
                    if (HiGain > 0.002f)
                        Mono += SampleLoopAntiAliasedMono(Bank->EvMotorHigh, RV.EvHighPos, HiStep) * HiGain;
                    if (RgGain > 0.002f)
                        Mono += SampleLoopAntiAliasedMono(Bank->EvRegenWhine, RV.EvRegenPos, RgStep) * RgGain;
                    if (RivalTireGain > 0.002f)
                        Mono += SampleLoopAntiAliasedMono(Bank->TrackTireSqueal, RV.SquealPos, TireStep) * RivalTireGain;
                    if (KerbGain > 0.002f)
                        Mono += SampleLoopAntiAliasedMono(Bank->TrackKerbRumble, RV.KerbPos, KerbStep) * KerbGain;
                    if (bRunRivalSpray)
                    {
                        const float SprayNz = RV.SprayRng.NextSigned();
                        RV.SprayHpLp += SprayHpCoef * (SprayNz - RV.SprayHpLp);
                        const float SprayHp = SprayNz - RV.SprayHpLp;
                        const float SprayFilt = RV.SprayBp.Tick(SprayHp);
                        Mono += SprayFilt * (RivalSprayGain + RV.PuddleBurstEnv * WakeDirectivity * SprayDistGate * 0.42f);
                        if (RV.PuddleBurstEnv > 0.f)
                        {
                            RV.PuddleBurstEnv *= PuddleBurstDecay;
                            if (RV.PuddleBurstEnv < 0.001f) RV.PuddleBurstEnv = 0.f;
                        }
                    }

                    RV.AirLp += AirCoef * (Mono * ContPackGain - RV.AirLp);
                    if (bUseTwoPoleAa) RV.AirLp2 += AirCoef * (RV.AirLp - RV.AirLp2);
                    else RV.AirLp2 = RV.AirLp;
                    const float Filt = RV.AirLp2;
                    float ItdL = Filt, ItdR = Filt;
                    if (!bSpeakerMode)
                        RV.Itd.Process(Filt, Sp.ItdDelaySamples, Sp.bDelayLeft, ItdL, ItdR);

                    OutL[I] += ItdL * GainL;
                    OutR[I] += ItdR * GainR;
                    const float RevSig = Filt * RefGain;
                    RevSendBufL[I] += RevSig * RevPanL;
                    RevSendBufR[I] += RevSig * RevPanR;
                }
            }

            // Audio 1.1 + Audio 2.1 Pillar C: Multi-Car Aero Bypass Whoosh (close high-speed rival pass-by air displacement).
            // Routed cleanly to AeroWind bus so it never triggers or muddies RivalPowertrain mud-carve!
            // In static TV broadcast mode, listener velocity is 0 so abeam passing speed is the car's ground speed
            // (fixes abeam whoosh collapse when radial velocity passes through 0 and State.SpeedKph == RV.SpeedKph!).
            {
                const float PassSpeedMps = (State.bTvBroadcast != 0u)
                    ? (RV.SpeedKph * (1.f / 3.6f))
                    : FMath::Max(FMath::Abs(Closing), FMath::Abs(RV.SpeedKph - State.SpeedKph) * (1.f / 3.6f));
                const float SpeedGate = FMath::SmoothStep(PA::WhooshMinPassMps, PA::WhooshFullPassMps, PassSpeedMps);
                float TargetWhoosh = 0.f;
                if (RV.DistanceM < PA::WhooshMaxDistM && SpeedGate > 0.001f)
                {
                    const float DistFade = 1.f - FMath::SmoothStep(PA::WhooshFadeStartM, PA::WhooshMaxDistM, RV.DistanceM);
                    const float DistRatio = RV.DistanceM / PA::WhooshRefDistM;
                    const float DistFalloff = DistFade / (1.f + DistRatio * DistRatio);
                    const float AbeamPeak = 0.42f + 0.58f * (1.f - RV.FrontDot * RV.FrontDot);
                    const float TransitBoost = 1.f + 0.35f * FMath::Clamp(FMath::Abs(RV.FrontDot - RV.PrevFrontDot) / FMath::Max(SubDt * 4.f, 0.005f), 0.f, 1.f);
                    TargetWhoosh = SpeedGate * DistFalloff * AbeamPeak * TransitBoost * RV.SlotEnv * FMath::Lerp(1.0f, 0.72f, HoodTrim);
                }
                RV.PrevFrontDot = RV.FrontDot;

                const float WhooshAtk = ComputeTauEnvCoef(SubDt, PA::WhooshAttackSec);
                const float WhooshRel = ComputeTauEnvCoef(SubDt, PA::WhooshReleaseSec);
                RV.WhooshEnv += ((TargetWhoosh > RV.WhooshEnv) ? WhooshAtk : WhooshRel) * (TargetWhoosh - RV.WhooshEnv);
                if (RV.WhooshEnv < PS::WallSlapGainEps && TargetWhoosh <= 0.f)
                {
                    RV.WhooshEnv = 0.f;
                }
                else if (RV.WhooshEnv > PA::SlotSilenceEpsilon)
                {
                    const float WhooshHz = FMath::Clamp((PA::WhooshBaseHz + PA::WhooshSpeedHzSpan * FMath::Clamp(PassSpeedMps / RS::WhooshSpeedRefMps, 0.f, 1.3f))
                        * RV.Doppler * (1.f - PS::GbClutchFloor * RV.FrontDot), PA::WhooshMinHz, PA::WhooshMaxHz);
                    if (FMath::Abs(WhooshHz - RV.LastWhooshHz) > PS::WallSlapMaxDistClampM || RV.LastWhooshHz <= 0.f)
                    {
                        RV.WhooshBp.Tune(Rate, WhooshHz, PA::WhooshQ);
                        RV.LastWhooshHz = WhooshHz;
                    }
                    const float BowLpCoef = ComputeOnePoleLpCoef(Rate, PA::WhooshBowLpHz);
                    const float Theta = (RV.Pan * RS::WhooshPanSpread + 1.f) * PS::QuarterPi;
                    const float WhooshGain = FMath::Min(RV.WhooshEnv, RS::UnderpassSendScale) * PA::WhooshMasterGain;
                    const float WG_L = WhooshGain * FMath::Cos(Theta) * PS::Sqrt2;
                    const float WG_R = WhooshGain * FMath::Sin(Theta) * PS::Sqrt2;
                    const float BowShare = RS::WhooshBowShare * (1.f - RS::WhooshBowFrontCut * FMath::Abs(RV.FrontDot));
                    for (int32 I = 0; I < Count; ++I)
                    {
                        const float Nz = RV.SprayRng.NextSigned();
                        RV.WhooshBowLp += BowLpCoef * (Nz - RV.WhooshBowLp);
                        const float WakeAir = RV.WhooshBp.Tick(Nz) * RS::WhooshWakeScale;
                        const float Sig = FastTanh((WakeAir + RV.WhooshBowLp * RS::WhooshBowBoost * BowShare) * RS::WhooshDriveScale);
                        AeroBus.BufL[I] += Sig * WG_L;
                        AeroBus.BufR[I] += Sig * WG_R;
                    }
                }
            }
        }
        else
        {
            const float MidNose = Unit(-RV.ExhaustDot);
            const float MidRear = Unit(RV.ExhaustDot);
            const float MidNoseLpCoef = ComputeOnePoleLpCoef(Rate, PA::RivalMidFieldNoseLpHz);
            const float MidOrientGain = (1.f - RS::RivalMidNoseAtten * MidNose + PA::RivalMidFieldRearBoost * MidRear) * ContPackGain;

            if (IsGt3IceProfile(RV.Profile))
            {
                const FEngineAudioProfile& EngProf = GetEngineAudioProfile(RV.Profile);
                const float Rpm = FMath::Clamp(RV.Rpm, EngProf.MinRpm, EngProf.MaxRpm);
                const float CutMul = (1.f - EngProf.ShiftCutDepth * RS::RivalMidCutScale * RV.Cut) * (1.f - RS::RivalMidOverrunCut * RV.Overrun);
                const double T2CrankInc = 0.5 * (double(Rpm) / 60.0) * double(Dt) * double(RV.Detune * RV.Doppler);

                if (RV.LastMidFieldProfile != RV.Profile)
                {
                    const PTA::FTier2SignatureSpec T2Spec = PTA::GetTier2SignatureSpec(RV.Profile);
                    RV.MidFieldFormant.Reset();
                    RV.MidFieldFormant.SetPeaking(Rate, T2Spec.FormantHz, T2Spec.FormantQ, T2Spec.FormantGainDb);
                    RV.LastMidFieldProfile = RV.Profile;
                }

                // Queue into 4-wide SoA SIMD Far Rival batch (flushed cleanly after loop).
                if (FarBatchCount < 4)
                {
                    FDeferredFarGt3& Entry = FarBatch[FarBatchCount++];
                    Entry.SlotIdx = V;
                    Entry.WaveParams = { RV.Profile, Rate, Rpm, EngProf.RevBaseRpm,
                        EngProf.RevBaseRpm + EngProf.RevSpanRpm, RV.LoadSmooth, RV.Overrun, CutMul, RV.Detune * RV.Doppler };
                    Entry.MidOrientGain = MidOrientGain;
                    Entry.MidNose = MidNose;
                    Entry.MidNoseWet = MidNose * RS::RivalMidNoseWetScale;
                    Entry.MidNoseLpCoef = MidNoseLpCoef;
                    Entry.AirCoef = AirCoef;
                    Entry.GainL = GainL; Entry.StepGainL = StepGainL;
                    Entry.GainR = GainR; Entry.StepGainR = StepGainR;
                    Entry.RefGain = RefGain; Entry.StepRefGain = StepRefGain;
                    Entry.RevPanL = RevPanL; Entry.RevPanR = RevPanR;
                    Entry.ItdDelaySamples = Sp.ItdDelaySamples;
                    Entry.bDelayLeft = Sp.bDelayLeft;
                    Entry.OutL = OutL; Entry.OutR = OutR;
                    Entry.T2CrankInc = T2CrankInc;
                }
            }
            else
            {
                const float MotorNorm = Unit(RV.MotorRpm / RS::EvRefMotorRpm);
                const double LowStep = double(FMath::Clamp(RS::RivalEvLowStepBase + RS::RivalEvLowStepSpan * FMath::Pow(MotorNorm, RS::RivalEvLowStepExp), RS::RivalEvLowStepMin, RS::RivalEvLowStepMax) * PitchMul);
                const double HiStep = double(FMath::Clamp(RS::RivalEvHiStepBase + RS::RivalEvHiStepSpan * FMath::Pow(MotorNorm, RS::RivalEvHiStepExp), RS::RivalEvHiStepMin, RS::RivalEvHiStepMax) * PitchMul);
                const float LowPresence = FMath::Max(Unit(RV.SpeedKph / 6.f), Unit(RV.MotorRpm / 3500.f) * 0.75f)
                    * (1.f - PS::SnapRevSpan * FMath::SmoothStep(PS::SnapRevBase, PS::LashMonoNegScale, MotorNorm));
                const float LowGain = (PS::OddEvenTiltScale + PS::BloomOverrunCut * LowPresence) * (PS::SnapRevBase + PS::SnapRevSpan * FMath::Max(RV.MotorLoad, RV.RegenLoad));
                const float HiGain = FMath::SmoothStep(0.04f, PS::SnapBaseAmp, MotorNorm) * (PS::TurboCutScale + 1.26f * MotorNorm) * (PS::DogLockDnGain + PS::ThroatClutchFloor * RV.MotorLoad);

                for (int32 I = 0; I < Count; ++I)
                {
                    GainL += StepGainL;
                    GainR += StepGainR;
                    RefGain += StepRefGain;

                    float Mono = SampleLoopAntiAliasedMono(Bank->EvInverterLow, RV.EvLowPos, LowStep) * LowGain;
                    if (HiGain > RS::OneShotGainMin)
                        Mono += SampleLoopAntiAliasedMono(Bank->EvMotorHigh, RV.EvHighPos, HiStep) * HiGain;
                    RV.AirLp += AirCoef * (Mono * ContPackGain - RV.AirLp);
                    const float Filt = RV.AirLp;
                    float ItdL = Filt, ItdR = Filt;
                    if (!bSpeakerMode)
                        RV.Itd.Process(Filt, Sp.ItdDelaySamples, Sp.bDelayLeft, ItdL, ItdR);
                    OutL[I] += ItdL * GainL;
                    OutR[I] += ItdR * GainR;
                    const float RevSig = Filt * RefGain;
                    RevSendBufL[I] += RevSig * RevPanL;
                    RevSendBufR[I] += RevSig * RevPanR;
                }
            }
        }
    }

    // Audio 3.0 Wave 3.0A Pillar 1: Execute deferred 4-wide SoA SIMD Far Rival waveguide + biquad + air-LP batch.
    if (FarBatchCount > 0)
    {
        FCombustionWaveguideVoice* BatchVoices[4] = {};
        FFarRivalBatchParams BatchParams[4];
        alignas(16) float BatchWaveBuf[4][SubBlockMax];
        float* BatchOutPtrs[4] = { BatchWaveBuf[0], BatchWaveBuf[1], BatchWaveBuf[2], BatchWaveBuf[3] };
        for (int32 K = 0; K < FarBatchCount; ++K)
        {
            BatchVoices[K] = &RivalVoices[FarBatch[K].SlotIdx].Waveguide;
            BatchParams[K] = FarBatch[K].WaveParams;
        }
        FCombustionWaveguideVoice::RenderFarRivalBatch4Simd(BatchVoices, BatchParams, BatchOutPtrs, FarBatchCount, Count);

        // Pack MidFieldFormant biquad + NoseLp + AirLp into 4-wide SIMD across all batched Far rivals!
        FBiquad4Simd Formant4;
        alignas(16) float Orient4[4]   = {};
        alignas(16) float NoseWet4[4]  = {};
        alignas(16) float NoseCoef4[4] = {};
        alignas(16) float NoseLp4[4]   = {};
        alignas(16) float AirCoef4[4]  = {};
        alignas(16) float AirLp4[4]    = {};
        for (int32 K = 0; K < FarBatchCount; ++K)
        {
            FRivalVoice& RV = RivalVoices[FarBatch[K].SlotIdx];
            Formant4.B0[K] = RV.MidFieldFormant.B0; Formant4.B1[K] = RV.MidFieldFormant.B1;
            Formant4.B2[K] = RV.MidFieldFormant.B2; Formant4.A1[K] = RV.MidFieldFormant.A1;
            Formant4.A2[K] = RV.MidFieldFormant.A2; Formant4.Z1[K] = RV.MidFieldFormant.Z1;
            Formant4.Z2[K] = RV.MidFieldFormant.Z2;
            Orient4[K]   = FarBatch[K].MidOrientGain;
            NoseWet4[K]  = (FarBatch[K].MidNose > PS::LegacyPopPitchJitter) ? FarBatch[K].MidNoseWet : 0.f;
            NoseCoef4[K] = FarBatch[K].MidNoseLpCoef;
            NoseLp4[K]   = RV.MidFieldNoseLp;
            AirCoef4[K]  = FarBatch[K].AirCoef;
            AirLp4[K]    = RV.AirLp;
        }
        const VectorRegister4Float VOrient   = VectorLoadAligned(Orient4);
        const VectorRegister4Float VNoseWet  = VectorLoadAligned(NoseWet4);
        const VectorRegister4Float VNoseCoef = VectorLoadAligned(NoseCoef4);
        const VectorRegister4Float VAirCoef  = VectorLoadAligned(AirCoef4);
        VectorRegister4Float VNoseLp = VectorLoadAligned(NoseLp4);
        VectorRegister4Float VAirLp  = VectorLoadAligned(AirLp4);
        FBiquad4Simd::FRegState FormantReg = Formant4.BeginBlock();

        alignas(16) float Wave4[4] = {};
        alignas(16) float Filt4[4] = {};
        for (int32 I = 0; I < Count; ++I)
        {
            for (int32 K = 0; K < FarBatchCount; ++K) Wave4[K] = BatchWaveBuf[K][I];
            VectorRegister4Float VSig = FormantReg.Process(VectorMultiply(VectorLoadAligned(Wave4), VOrient));
            VNoseLp = VectorMultiplyAdd(VNoseCoef, VectorSubtract(VSig, VNoseLp), VNoseLp);
            VSig    = VectorMultiplyAdd(VNoseWet, VectorSubtract(VNoseLp, VSig), VSig);
            VAirLp  = VectorMultiplyAdd(VAirCoef, VectorSubtract(VSig, VAirLp), VAirLp);
            VectorStoreAligned(VAirLp, Filt4);

            for (int32 K = 0; K < FarBatchCount; ++K)
            {
                FDeferredFarGt3& E = FarBatch[K];
                FRivalVoice& RV = RivalVoices[E.SlotIdx];
                E.GainL += E.StepGainL;
                E.GainR += E.StepGainR;
                E.RefGain += E.StepRefGain;
                const float Filt = Filt4[K];
                float ItdL = Filt, ItdR = Filt;
                if (!bSpeakerMode)
                    RV.Itd.Process(Filt, E.ItdDelaySamples, E.bDelayLeft, ItdL, ItdR);
                E.OutL[I] += ItdL * E.GainL;
                E.OutR[I] += ItdR * E.GainR;
                const float RevSig = Filt * E.RefGain;
                RevSendBufL[I] += RevSig * E.RevPanL;
                RevSendBufR[I] += RevSig * E.RevPanR;
            }
        }
        Formant4.EndBlock(FormantReg);
        VectorStoreAligned(VNoseLp, NoseLp4);
        VectorStoreAligned(VAirLp,  AirLp4);
        for (int32 K = 0; K < FarBatchCount; ++K)
        {
            FDeferredFarGt3& E = FarBatch[K];
            FRivalVoice& RV = RivalVoices[E.SlotIdx];
            RV.MidFieldFormant.Z1 = Formant4.Z1[K];
            RV.MidFieldFormant.Z2 = Formant4.Z2[K];
            RV.MidFieldNoseLp = NoseLp4[K];
            RV.AirLp = AirLp4[K];
            RV.Gt3CrankPhase720 += E.T2CrankInc * double(Count);
            RV.Gt3CrankPhase720 -= FMath::FloorToDouble(RV.Gt3CrankPhase720);
        }
    }
}

void FVoice::RenderDistantPackBedSubBlock(int32 Count)
{
    namespace DPB = DistantPackBedAcoustics;
    if (Count <= 0) return;

    const FDistantPackBedFrame& Src = State.DistantPackBed;
    const float SubDt = Dt * float(Count);
    const float SmoothCoef = ComputeRateEnvCoef(SubDt, DPB::EnvSmoothRateHz);

    const float TargetEnergy = (Src.CarCount > 0u && FMath::IsFinite(Src.Energy))
        ? FMath::Clamp(Src.Energy, 0.f, 2.5f)
        : 0.f;
    // Saturate dense distant fields logarithmically so 12-20 car grids feel massive without pumping MasterLimiter.
    const float TargetEnv = (TargetEnergy > 0.004f)
        ? FMath::Clamp(FMath::Sqrt(TargetEnergy) * 0.88f, 0.f, 1.45f)
        : 0.f;
    DistantPackBed.Env += SmoothCoef * (TargetEnv - DistantPackBed.Env);
    if (DistantPackBed.Env < DPB::ActiveEps && TargetEnv <= 0.f)
    {
        DistantPackBed.Env = 0.f;
        return;
    }

    if (!DistantPackBed.bFiltersInit)
    {
        DistantPackBed.BodyBp.Tune(Rate, DPB::BodyBpHz, DPB::BodyBpQ);
        DistantPackBed.SnarlBp.Tune(Rate, DPB::SnarlBpHz, DPB::SnarlBpQ);
        DistantPackBed.SprayBp.Tune(Rate, DPB::SprayBpHz, DPB::SprayBpQ);
        DistantPackBed.BodyBpR.Tune(Rate, DPB::BodyBpHz * 1.045f, DPB::BodyBpQ);
        DistantPackBed.SnarlBpR.Tune(Rate, DPB::SnarlBpHz * 1.035f, DPB::SnarlBpQ);
        DistantPackBed.SprayBpR.Tune(Rate, DPB::SprayBpHz * 1.03f, DPB::SprayBpQ);
        DistantPackBed.bFiltersInit = true;
    }

    const float TargetPan  = FMath::Clamp(FMath::IsFinite(Src.Pan) ? Src.Pan : 0.f, -1.f, 1.f);
    const float TargetRpm  = FMath::Clamp(FMath::IsFinite(Src.MeanRpm) ? Src.MeanRpm : 5200.f, 1200.f, 9200.f);
    const float TargetLoad = Unit(FMath::IsFinite(Src.MeanLoad) ? Src.MeanLoad : 0.5f);
    const float TargetDist = FMath::Clamp(FMath::IsFinite(Src.MeanDistM) ? Src.MeanDistM : 85.f, 15.f, DPB::MaxDistM);
    const float TargetWet  = Unit(FMath::IsFinite(Src.MeanWetSpray) ? Src.MeanWetSpray : 0.f);
    const float RawEL = (Src.CarCount > 0u && FMath::IsFinite(Src.EnergyL)) ? FMath::Clamp(Src.EnergyL, 0.f, 2.5f) : 0.f;
    const float RawER = (Src.CarCount > 0u && FMath::IsFinite(Src.EnergyR)) ? FMath::Clamp(Src.EnergyR, 0.f, 2.5f) : 0.f;
    const bool bUseSplitStereo = (RawEL + RawER > 1e-4f) || (DistantPackBed.EnergyLSmooth + DistantPackBed.EnergyRSmooth > 1e-4f);
    DistantPackBed.EnergyLSmooth += SmoothCoef * (RawEL - DistantPackBed.EnergyLSmooth);
    DistantPackBed.EnergyRSmooth += SmoothCoef * (RawER - DistantPackBed.EnergyRSmooth);
    if (DistantPackBed.EnergyLSmooth < 1e-5f && RawEL <= 0.f) DistantPackBed.EnergyLSmooth = 0.f;
    if (DistantPackBed.EnergyRSmooth < 1e-5f && RawER <= 0.f) DistantPackBed.EnergyRSmooth = 0.f;
    DistantPackBed.PanSmooth  += SmoothCoef * (TargetPan  - DistantPackBed.PanSmooth);
    DistantPackBed.RpmSmooth  += SmoothCoef * (TargetRpm  - DistantPackBed.RpmSmooth);
    DistantPackBed.LoadSmooth += SmoothCoef * (TargetLoad - DistantPackBed.LoadSmooth);
    DistantPackBed.DistSmooth += SmoothCoef * (TargetDist - DistantPackBed.DistSmooth);
    DistantPackBed.WetSmooth  += SmoothCoef * (TargetWet  - DistantPackBed.WetSmooth);

    // Route strictly into FarRivalBuf so 3-band HDR smoothly ducks the distant bed under the 4 Hero cars & Ego!
    Mixer.MarkFarRivalActive();
    float* FarOutL = Mixer.GetFarRivalBufL();
    float* FarOutR = Mixer.GetFarRivalBufR();
    float* RevSendBufL = Mixer.GetReverbSendBufferL();
    float* RevSendBufR = Mixer.GetReverbSendBufferR();

    const float HoodTrim = Unit(Persp.Enclosure);
    const float FarTrim  = Unit(Persp.ExteriorDist);
    const float PerspMul = (1.f - 0.28f * HoodTrim) * (1.f - 0.14f * FarTrim);
    const float RivalBusScale = Mixer.Bus(EAudioBus::RivalPowertrain).bMuted ? 0.f : FMath::Max(Mixer.Bus(EAudioBus::RivalPowertrain).Fader, 0.f);
    const float BedGain = DistantPackBed.Env * DPB::MasterGain * PerspMul * (0.48f + 0.52f * DistantPackBed.LoadSmooth);
    const float RevGain = BedGain * DPB::RevSendScale * RivalBusScale;
    const float WetGain = DistantPackBed.WetSmooth * DPB::WetSprayGain * DistantPackBed.Env * PerspMul;

    float GL = 0.f, GR = 0.f, RL = 0.f, RR = 0.f;
    if (bUseSplitStereo)
    {
        // Audio 4.0 Wave 4.0A: Preserve flanking stereo width via split EnergyL/EnergyR so distant cars
        // on both left and right flanks stay wide instead of collapsing to mono at Pan == 0!
        const float SumE = FMath::Max(DistantPackBed.EnergyLSmooth + DistantPackBed.EnergyRSmooth, 1e-4f);
        const float ShareL = FMath::Sqrt(FMath::Clamp(DistantPackBed.EnergyLSmooth / SumE, 0.f, 1.f));
        const float ShareR = FMath::Sqrt(FMath::Clamp(DistantPackBed.EnergyRSmooth / SumE, 0.f, 1.f));
        GL = BedGain * ShareL * 1.41421356f;
        GR = BedGain * ShareR * 1.41421356f;
        RL = RevGain * ShareL * 1.41421356f;
        RR = RevGain * ShareR * 1.41421356f;
    }
    else
    {
        const float Theta = (DistantPackBed.PanSmooth * 0.78f + 1.f) * 0.25f * UE_PI;
        GL = BedGain * FMath::Cos(Theta) * 1.41421356f;
        GR = BedGain * FMath::Sin(Theta) * 1.41421356f;
        RL = RevGain * FMath::Cos(Theta) * 1.41421356f;
        RR = RevGain * FMath::Sin(Theta) * 1.41421356f;
    }

    const float DistFrac = Unit((DistantPackBed.DistSmooth - 25.f) / 140.f);
    const float AirFc = FMath::Lerp(DPB::AirLpMaxHz, DPB::AirLpMinHz, DistFrac);
    const float AirCoef = ComputeOnePoleLpCoef(Rate, AirFc);

    // Three incommensurate detuned firing-order pulses (Flat-6 / V8 / V10 aggregate) + broadband exhaust turbulence
    // keeps the distant pack field rich and non-tonal (zero sine-chord artifact!).
    const float BaseHz = DistantPackBed.RpmSmooth / 60.f;
    const float Step0 = FMath::Clamp(BaseHz * 3.04f, 55.f, 520.f) * Dt;
    const float Step1 = FMath::Clamp(BaseHz * 3.97f, 70.f, 640.f) * Dt;
    const float Step2 = FMath::Clamp(BaseHz * 4.93f, 85.f, 780.f) * Dt;
    const float* RESTRICT Lut = GSineLut2048.Table;

    for (int32 I = 0; I < Count; ++I)
    {
        const float Nz0 = DistantPackBed.Rng.NextSigned();
        const float Nz1 = DistantPackBed.Rng.NextSigned();
        const float Jit = 1.f + 0.015f * Nz0;
        DistantPackBed.Phase0 += Step0 * Jit; if (DistantPackBed.Phase0 >= 1.f) DistantPackBed.Phase0 -= 1.f;
        DistantPackBed.Phase1 += Step1 * (2.f - Jit); if (DistantPackBed.Phase1 >= 1.f) DistantPackBed.Phase1 -= 1.f;
        DistantPackBed.Phase2 += Step2 * Jit; if (DistantPackBed.Phase2 >= 1.f) DistantPackBed.Phase2 -= 1.f;

        const float P0 = Lut[uint32(DistantPackBed.Phase0 * 2048.f) & 2047u];
        const float P1 = Lut[uint32(DistantPackBed.Phase1 * 2048.f) & 2047u];
        const float P2 = Lut[uint32(DistantPackBed.Phase2 * 2048.f) & 2047u];
        const float AggPulse = 0.34f * P0 + 0.36f * P1 + 0.30f * P2;
        const float BodyRoar  = DistantPackBed.BodyBp.Tick(AggPulse * 0.72f + Nz0 * 0.95f);
        const float SnarlWash = DistantPackBed.SnarlBp.Tick(Nz1 * (0.65f + 0.35f * FMath::Abs(AggPulse)));
        float SigL = FastTanh((BodyRoar * 1.15f + SnarlWash * 0.85f) * 1.25f);
        if (WetGain > 0.002f)
        {
            SigL += DistantPackBed.SprayBp.Tick(Nz0) * (WetGain / FMath::Max(BedGain, 0.02f));
        }

        DistantPackBed.AirLp1 += AirCoef * (SigL - DistantPackBed.AirLp1);
        DistantPackBed.AirLp2 += AirCoef * (DistantPackBed.AirLp1 - DistantPackBed.AirLp2);
        const float FiltL = DistantPackBed.AirLp2;

        float FiltR = FiltL;
        if (bUseSplitStereo)
        {
            const float NzR0 = DistantPackBed.Rng.NextSigned();
            const float NzR1 = DistantPackBed.Rng.NextSigned();
            const float JitR = 1.f + 0.015f * NzR0;
            DistantPackBed.PhaseR0 += Step0 * 1.013f * JitR; if (DistantPackBed.PhaseR0 >= 1.f) DistantPackBed.PhaseR0 -= 1.f;
            DistantPackBed.PhaseR1 += Step1 * 0.989f * (2.f - JitR); if (DistantPackBed.PhaseR1 >= 1.f) DistantPackBed.PhaseR1 -= 1.f;
            DistantPackBed.PhaseR2 += Step2 * 1.007f * JitR; if (DistantPackBed.PhaseR2 >= 1.f) DistantPackBed.PhaseR2 -= 1.f;
            const float PR0 = Lut[uint32(DistantPackBed.PhaseR0 * 2048.f) & 2047u];
            const float PR1 = Lut[uint32(DistantPackBed.PhaseR1 * 2048.f) & 2047u];
            const float PR2 = Lut[uint32(DistantPackBed.PhaseR2 * 2048.f) & 2047u];
            const float AggPulseR = 0.34f * PR0 + 0.36f * PR1 + 0.30f * PR2;
            const float BodyRoarR  = DistantPackBed.BodyBpR.Tick(AggPulseR * 0.72f + NzR0 * 0.95f);
            const float SnarlWashR = DistantPackBed.SnarlBpR.Tick(NzR1 * (0.65f + 0.35f * FMath::Abs(AggPulseR)));
            float SigR = FastTanh((BodyRoarR * 1.15f + SnarlWashR * 0.85f) * 1.25f);
            if (WetGain > 0.002f)
            {
                SigR += DistantPackBed.SprayBpR.Tick(NzR0) * (WetGain / FMath::Max(BedGain, 0.02f));
            }
            DistantPackBed.AirLp1R += AirCoef * (SigR - DistantPackBed.AirLp1R);
            DistantPackBed.AirLp2R += AirCoef * (DistantPackBed.AirLp1R - DistantPackBed.AirLp2R);
            FiltR = DistantPackBed.AirLp2R;
        }

        FarOutL[I] += FiltL * GL;
        FarOutR[I] += FiltR * GR;
        RevSendBufL[I] += FiltL * RL;
        RevSendBufR[I] += FiltR * RR;
    }
}
}
