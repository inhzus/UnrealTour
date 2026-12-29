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
    DistanceM = 100.f; Pan = 0.f; FrontDot = 0.f; ExhaustDot = 0.f;
    Doppler = 1.f;
    UnderpassBoost = 0.f;
    Cut = 0.f; Blip = 0.f;
    Gear = 0;
    bCutEngaged = false;
    bBlipEngaged = false;
    bJustSnapped = false;
    StealFadeOut = 0.f;
    StealFadeTime = 0.f;
    for (int32 I = 0; I < FEngineAudioProfile::MaxOnBands; ++I) Gt3OnPos[I] = 0.0;
    for (int32 I = 0; I < FEngineAudioProfile::MaxOffBands; ++I) Gt3OffPos[I] = 0.0;
    for (int32 I = 0; I < FEngineAudioProfile::MaxIntakeBands; ++I) Gt3IntakePos[I] = 0.0;
    Gt3TurboSpoolPos = 0.0;
    Gt3GearboxPos = 0.0;
    EvLowPos = EvHighPos = EvRegenPos = SquealPos = KerbPos = 0.0;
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
    ExhaustDot = FMath::Clamp(FMath::IsFinite(Target.ExhaustDot) ? Target.ExhaustDot : 0.f, -1.f, 1.f);
    Doppler = FSpatializer::ComputeDopplerRatio(Target.RadialVelMps);
    UnderpassBoost = FMath::Clamp(FMath::IsFinite(Target.UnderpassBoost) ? Target.UnderpassBoost : 0.f, 0.f, UnderpassReverbBoostMax);
    Gear = Target.Gear;
    Cut = Unit(Target.PhysicsShiftCut);
    Blip = Unit(Target.PhysicsBlip);
    bCutEngaged = Cut > PowertrainSynthTuning::ShiftEdgeCutOn || (IsGt3IceProfile(Profile) && Target.ShiftPhase == uint8(EShiftPhase::UpshiftCut));
    bBlipEngaged = Blip > PowertrainSynthTuning::ShiftEdgeBlipOn || (IsGt3IceProfile(Profile) && Target.ShiftPhase == uint8(EShiftPhase::DownshiftBlip));

    const uint32 Seed = uint32(FMath::Max(CarIndex, 0) + 1);
    for (int32 I = 0; I < FEngineAudioProfile::MaxOnBands; ++I) Gt3OnPos[I] = double(Seed * 7919u + uint32(I) * 2311u);
    for (int32 I = 0; I < FEngineAudioProfile::MaxOffBands; ++I) Gt3OffPos[I] = double(Seed * 6131u + uint32(I) * 1997u);
    for (int32 I = 0; I < FEngineAudioProfile::MaxIntakeBands; ++I) Gt3IntakePos[I] = double(Seed * 5233u + uint32(I) * 1741u);
    Gt3TurboSpoolPos = double(Seed * 4817u);
    Gt3GearboxPos = double(Seed * 3923u);
    if (IsGt3IceProfile(Profile))
    {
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
    ExhaustDot = FMath::Clamp(FMath::IsFinite(Target.ExhaustDot) ? Target.ExhaustDot : 0.f, -1.f, 1.f);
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
    float* OutL = RivalBus.BufL;
    float* OutR = RivalBus.BufR;
    float* RevSendBuf = Mixer.GetReverbSendBuffer();

    const float SubDt = Dt * float(Count);
    const float InvCount = 1.f / float(FMath::Max(Count, 1));
    const float SubSlow = ComputeRateEnvCoef(SubDt, PA::PowertrainSlowRateHz);
    const float SubSpatial = ComputeRateEnvCoef(SubDt, PA::SpatialTrackRateHz);
    const float SubDoppler = ComputeRateEnvCoef(SubDt, PA::DopplerTrackRateHz);
    const float SubFast = ComputeRateEnvCoef(SubDt, PA::TireFastRateHz);
    const float AttackStep = ComputeRateEnvCoef(SubDt, PA::SlotAttackRateHz);
    const float ReleaseStep = ComputeRateEnvCoef(SubDt, PA::SlotReleaseRateHz);
    const float RateScale = PA::NominalSampleRateHz / Rate;
    const float HoodTrim = Unit(State.Hood);
    const float FarTrim = Unit(State.Far);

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
        const float TargetExhaust = FMath::Clamp(FMath::IsFinite(Src.ExhaustDot) ? Src.ExhaustDot : 0.f, -1.f, 1.f);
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
        RV.ExhaustDot += SubSpatial * (TargetExhaust - RV.ExhaustDot);
        RV.UnderpassBoost += SubSlow * (TargetUnderpass - RV.UnderpassBoost);
        RV.Doppler += SubDoppler * (TargetDoppler - RV.Doppler);

        if (bHero)
        {
            RV.TireScrub += SubFast * (FMath::Clamp(FMath::IsFinite(Src.TireScrub) ? Src.TireScrub : 0.f, 0.f, 2.f) - RV.TireScrub);
            RV.Kerb += SubFast * (FMath::Clamp(FMath::IsFinite(Src.Kerb) ? Src.Kerb : 0.f, 0.f, 2.f) - RV.Kerb);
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
                        if (const FSample* FlutS = PickOneShot(EngProf.WastegateFlutterGroup))
                            RV.TriggerOneShot(*FlutS, (0.92f + PS::DriveClutchOffset * RV.PrevTurboBoost) * RV.Detune * RV.Doppler,
                                EngProf.TurboFlutterGain * PS::ThroatClutchFloor * FlutterFrontScale * FMath::SmoothStep(PS::ActuatorClickDnGain, PS::LashMonoNegScale, RV.PrevTurboBoost));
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
                    if (const FSample* PopS = PickOneShot(EngProf.ExhaustPopGroup))
                        RV.TriggerOneShot(*PopS, (PS::DownBlipPitchBase + PS::GbClutchFloor * Rev + PS::DriveZoneOffset * Rng.NextSigned()) * RV.Detune * RV.Doppler,
                            PS::LegacyUpPopGain * PopRearScale);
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
            const FEngineAudioProfile& AaProf = GetEngineAudioProfile(RV.Profile);
            const int32 AaOnCount = FMath::Clamp(AaProf.OnCount, 1, FEngineAudioProfile::MaxOnBands);
            const float AaRpm = FMath::Clamp(RV.Rpm, AaProf.MinRpm, AaProf.MaxRpm);
            const float AaRev = Unit((AaRpm - AaProf.RevBaseRpm) / FMath::Max(AaProf.RevSpanRpm, 1.f));
            int32 AaOnHi = AaOnCount - 1;
            for (int32 I = 0; I < AaOnCount; ++I) { if (AaRpm <= AaProf.OnRpms[I]) { AaOnHi = I; break; } }
            const int32 AaOnLo = FMath::Max(0, AaOnHi - 1);
            PeakResampleStep = FMath::Clamp(AaRpm / FMath::Max(AaProf.OnRpms[AaOnLo], 1.f), RS::RivalMidPitchMin, RS::RivalMidPitchMax) * PitchMul;
            if (AaProf.bTurbocharged && RV.TurboBoost > PS::DriveZoneOffset)
            {
                const float TurboStepEst = FMath::Clamp(FMath::Lerp(AaProf.TurboPitchMin, AaProf.TurboPitchMax,
                    Unit(PS::SnapBaseAmp * AaRev + PS::SnapSpanAmp * RV.TurboBoost)), PS::TurboSpoolPitchMin, PS::TurboSpoolPitchMax) * PitchMul;
                PeakResampleStep = FMath::Max(PeakResampleStep, TurboStepEst);
            }
        }

        FSpatialSourceParams SpParams;
        SpParams.DistanceM = RV.DistanceM;
        SpParams.Pan = RV.Pan;
        SpParams.FrontDot = RV.FrontDot;
        SpParams.ExhaustDot = RV.ExhaustDot;
        SpParams.RadialVelMps = Closing;
        SpParams.HoodTrim = HoodTrim;
        SpParams.FarTrim = FarTrim;
        SpParams.TimbreTilt = RV.TimbreTilt;
        SpParams.MaxResampleStep = PeakResampleStep;
        SpParams.Category = (RV.Profile == EVehicleProfile::EV_SU7Ultra) ? ESpatialCategory::RivalEV : ESpatialCategory::RivalGT3;
        const FSpatialResult Sp = FSpatializer::Evaluate(SpParams, Rate);

        const float TargetGainL = Sp.GainL * RV.SlotEnv;
        const float TargetGainR = Sp.GainR * RV.SlotEnv;
        const float RivalUnderpass = FMath::Clamp(RV.UnderpassBoost, 0.f, UnderpassReverbBoostMax);
        const float ZoneDistGate = (bZoneReflective && RV.DistanceM < PA::RivalZoneWallMaxDistM)
            ? (1.f - FMath::SmoothStep(RS::ZoneDistFadeStartM, PA::RivalZoneWallMaxDistM, RV.DistanceM))
            : 0.f;
        const float ZoneWallRefSend = Sp.SpatialGain * ZoneWallBase * ZoneDistGate * RV.SlotEnv;
        const float TargetRefGain = (Sp.ReverbSend * RevSendScale + Sp.SpatialGain * RivalUnderpass * RS::UnderpassSendScale * RivalBusScale) * RV.SlotEnv + ZoneWallRefSend;
        const float AirCoef = Sp.AirLpCoef;
        const bool bUseTwoPoleAa = (PeakResampleStep > RS::TwoPoleAaThreshold);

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
                const int32 OnCount = FMath::Clamp(EngProf.OnCount, 1, FEngineAudioProfile::MaxOnBands);
                const int32 OffCount = FMath::Clamp(EngProf.OffCount, 1, FEngineAudioProfile::MaxOffBands);
                const float Rpm = FMath::Clamp(RV.Rpm, EngProf.MinRpm, EngProf.MaxRpm);
                const float Rev = Unit((Rpm - EngProf.RevBaseRpm) / FMath::Max(EngProf.RevSpanRpm, 1.f));
                int32 OnHi = OnCount - 1;
                for (int32 I = 0; I < OnCount; ++I) { if (Rpm <= EngProf.OnRpms[I]) { OnHi = I; break; } }
                const int32 OnLo = FMath::Max(0, OnHi - 1);
                const float OnSpan = FMath::Max(EngProf.OnRpms[OnHi] - EngProf.OnRpms[OnLo], 1.f);
                const float OnAlpha = (OnLo == OnHi) ? 0.f : Unit((Rpm - EngProf.OnRpms[OnLo]) / OnSpan);
                const float OnWLo = FMath::Cos(OnAlpha * PS::HalfPi);
                const float OnWHi = FMath::Sin(OnAlpha * PS::HalfPi);
                const double OnStep0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnLo], 1.f), PS::SamplePitchMin, PS::SamplePitchMax) * PitchMul);
                const double OnStep1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnHi], 1.f), PS::SamplePitchMin, PS::SamplePitchMax) * PitchMul);

                int32 OffHi = OffCount - 1;
                for (int32 I = 0; I < OffCount; ++I) { if (Rpm <= EngProf.OffRpms[I]) { OffHi = I; break; } }
                const int32 OffLo = FMath::Max(0, OffHi - 1);
                const float OffSpan = FMath::Max(EngProf.OffRpms[OffHi] - EngProf.OffRpms[OffLo], 1.f);
                const float OffAlpha = (OffLo == OffHi) ? 0.f : Unit((Rpm - EngProf.OffRpms[OffLo]) / OffSpan);
                const float OffWLo = FMath::Cos(OffAlpha * PS::HalfPi);
                const float OffWHi = FMath::Sin(OffAlpha * PS::HalfPi);
                const double OffStep0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffLo], 1.f), PS::SamplePitchMin, PS::SamplePitchMax) * PitchMul);
                const double OffStep1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffHi], 1.f), PS::SamplePitchMin, PS::SamplePitchMax) * PitchMul);

                const FSample* OnSampleLo = Bank->GetSample(EngProf.OnSamples[OnLo]);
                const FSample* OnSampleHi = Bank->GetSample(EngProf.OnSamples[OnHi]);
                const FSample* OffSampleLo = Bank->GetSample(EngProf.OffSamples[OffLo]);
                const FSample* OffSampleHi = Bank->GetSample(EngProf.OffSamples[OffHi]);

                const float OffMix = Unit(RV.Overrun * RS::RivalOffOverrunW + (1.f - RV.LoadSmooth) * RS::RivalOffLoadW * Unit((Rpm - RS::RivalOffRpmBase) / RS::RivalOffRpmSpan));
                const float OnWeight = FMath::Cos(OffMix * PS::HalfPi);
                const float OffWeight = FMath::Sin(OffMix * PS::HalfPi);
                const float IdleFloor = EngProf.IdleFloorBase + EngProf.IdleFloorRise * FMath::SmoothStep(EngProf.MinRpm, PS::IdleSmoothHiRpm, Rpm);
                const float RpmBuild = EngProf.RpmBuildBase + EngProf.RpmBuildScale * FMath::Pow(Rev, EngProf.RpmBuildExp);
                const float LoadBoost = EngProf.LoadBoostBase + EngProf.LoadBoostScale * RV.LoadSmooth;
                const float CutMul = 1.f - EngProf.ShiftCutDepth * RV.Cut;
                const float EngGain = (IdleFloor + RpmBuild * LoadBoost) * EngProf.MasterEngineGain;
                const bool bUseOff = (OffWeight > RS::SprayMinActive);

                const float HalfOrderHz = (Rpm / PTA::FourStrokeRpmToHalfOrderHz) * RV.Detune * RV.Doppler;
                const float BloomEnv = Unit(RV.LoadSmooth) * (1.f - PS::SnapRevSpan * RV.Overrun);
                float AllOrdGain[FCombustionOrderSpec::NumOrders];
                const float HeroCoreNorm = ComputeOrderSpecCoreNorm(EngProf.Orders);
                ComputeCrankOrderGains<false>(EngProf.Orders, HeroCoreNorm, HalfOrderHz, Rate, BloomEnv, Rev, RV.Overrun, 0.f, 1.f, AllOrdGain);
                int32 TopIdx[4] = { 0, 1, 2, 3 };
                float TopGain[4] = { -1.f, -1.f, -1.f, -1.f };
                for (int32 K = 0; K < FCombustionOrderSpec::NumOrders; ++K)
                {
                    const float G = AllOrdGain[K];
                    if (G > TopGain[3])
                    {
                        int32 Pos = 3;
                        while (Pos > 0 && G > TopGain[Pos - 1])
                        {
                            TopGain[Pos] = TopGain[Pos - 1];
                            TopIdx[Pos] = TopIdx[Pos - 1];
                            --Pos;
                        }
                        TopGain[Pos] = G;
                        TopIdx[Pos] = K;
                    }
                }
                const double RivCrankInc720 = 0.5 * (double(Rpm) / 60.0) * double(Dt) * double(RV.Detune * RV.Doppler);
                const uint32 RivPhaseStart32 = uint32(RV.Gt3CrankPhase720 * 4294967296.0);
                const uint32 RivPhaseStep32 = uint32(RivCrankInc720 * 4294967296.0 + 0.5);
                uint32 RivOrdPhase[4];
                uint32 RivOrdStep[4];
                float RivOrdGain[4];
                const float CoreWeight = RS::HeroCoreWeight;
                const float TexWeightOn = OnWeight * RS::HeroTexWeight;
                const float TexWeightOff = OffWeight * RS::HeroTexWeight;
                for (int32 M = 0; M < 4; ++M)
                {
                    const int32 K = TopIdx[M];
                    const uint32 Mult = uint32(EngProf.Orders.Order2x[K]);
                    RivOrdStep[M] = RivPhaseStep32 * Mult;
                    RivOrdPhase[M] = RivPhaseStart32 * Mult + EngProf.Orders.PhaseOffset[K] + 0x00100000u;
                    RivOrdGain[M] = FMath::Max(TopGain[M], 0.f) * CoreWeight;
                }
                const float* RESTRICT LutTable = GSineLut2048.Table;

                const float SatDrive = 1.f + RV.LoadSmooth * (EngProf.SatDriveBase + EngProf.SatDriveRev * Rev);
                const float SatAsym = EngProf.SatAsym * RV.LoadSmooth * (PS::SatAsymBase + PS::SatAsymRev * Rev);
                const float SatNorm = 1.f / (1.f + PS::SatNormSlope * (SatDrive - 1.f));

                const float NoseFactor = Unit(-RV.ExhaustDot);
                const float RearFactor = Unit(RV.ExhaustDot);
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
                        RV.NoseLp.SetLowPass(Rate, FMath::Lerp(PA::RivalNoseLpOpenHz, PA::RivalNoseLpClosedHz, NoseFactor), PS::ButterworthQ);
                    else
                        RV.NoseLp.SetBypass();
                    RV.LastFilterProfile = RV.Profile;
                    RV.LastRearFactor = RearFactor;
                    RV.LastNoseFactor = NoseFactor;
                }
                const float TailpipeOrientScale = (1.f - PA::RivalNoseAttenMax * NoseFactor) * FMath::Lerp(1.f, RearMakeup, RearFactor);

                const int32 IntakeCount = FMath::Clamp(EngProf.IntakeCount, 0, FEngineAudioProfile::MaxIntakeBands);
                const float LayoutIntakeScale = (RV.Profile == EVehicleProfile::GT3_Flat6) ? RS::RivalFlat6IntakeScale
                    : ((RV.Profile == EVehicleProfile::GT3_V8_AMG) ? RS::RivalAmgIntakeScale : 1.0f);
                const float RivIntakeGain = (NoseFactor > PS::DriveZoneOffset && IntakeCount > 0)
                    ? ((RS::RivalIntakeNoseBase + RS::RivalIntakeNoseSpan * NoseFactor) * LayoutIntakeScale * (PS::SnapBaseAmp + PS::SnapSpanAmp * RV.Throttle) * EngGain * CutMul)
                    : 0.f;
                const bool bUseRivIntake = (RivIntakeGain > 0.004f);
                int32 InHi = FMath::Max(0, IntakeCount - 1), InLo = 0;
                float InWLo = 1.f, InWHi = 0.f;
                double InStep0 = 1.0, InStep1 = 1.0;
                const FSample* InSampleLo = nullptr;
                const FSample* InSampleHi = nullptr;
                if (bUseRivIntake)
                {
                    for (int32 I = 0; I < IntakeCount; ++I) { if (Rpm <= EngProf.IntakeRpms[I]) { InHi = I; break; } }
                    InLo = FMath::Max(0, InHi - 1);
                    const float InSpan = FMath::Max(EngProf.IntakeRpms[InHi] - EngProf.IntakeRpms[InLo], 1.f);
                    const float InAlpha = (InLo == InHi) ? 0.f : Unit((Rpm - EngProf.IntakeRpms[InLo]) / InSpan);
                    InWLo = FMath::Cos(InAlpha * PS::HalfPi);
                    InWHi = FMath::Sin(InAlpha * PS::HalfPi);
                    InStep0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.IntakeRpms[InLo], 1.f), PS::SamplePitchMin, PS::IntakePitchMax) * PitchMul);
                    InStep1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.IntakeRpms[InHi], 1.f), PS::SamplePitchMin, PS::IntakePitchMax) * PitchMul);
                    InSampleLo = Bank->GetSample(EngProf.IntakeSamples[InLo]);
                    InSampleHi = (InHi != InLo) ? Bank->GetSample(EngProf.IntakeSamples[InHi]) : nullptr;
                }

                const float TurboOrientScale = 1.0f + RS::RivalTurboNoseBoost * NoseFactor - RS::RivalTurboRearCut * RearFactor;
                const FSample* RivTurboSample = (EngProf.bTurbocharged && RV.TurboBoost > PS::DriveZoneOffset)
                    ? Bank->GetSample(EngProf.TurboSpoolSample) : nullptr;
                const double RivTurboStep = RivTurboSample
                    ? double(FMath::Clamp(FMath::Lerp(EngProf.TurboPitchMin, EngProf.TurboPitchMax,
                        Unit(PS::SnapBaseAmp * Rev + PS::SnapSpanAmp * RV.TurboBoost)), PS::TurboSpoolPitchMin, PS::TurboSpoolPitchMax) * PitchMul)
                    : 0.0;
                const float RivTurboGain = RivTurboSample
                    ? (FMath::SmoothStep(0.08f, PS::LashMonoNegScale, RV.TurboBoost) * (PTA::OverrunHollowMixScale + PS::BloomOverrunCut * RV.LoadSmooth)
                        * EngProf.TurboSpoolGain * RS::RivalTurboGainScale * TurboOrientScale)
                    : 0.f;

                const FSample* RivGbSample = nullptr;
                double RivGbStep = 0.0;
                float RivGbGain = 0.f;
                float RivCloseCrackleGain = 0.f;
                if (RV.DistanceM < PTA::RivalCloseLayerMaxDistM)
                {
                    const float CloseProx = 1.f - FMath::SmoothStep(PTA::RivalCloseLayerFadeStartM, PTA::RivalCloseLayerMaxDistM, RV.DistanceM);
                    if (RV.Gear > 0 && RV.SpeedKph > RS::RivalGbMinKph)
                    {
                        RivGbSample = Bank->GetSample(EngProf.GearboxSample);
                        if (RivGbSample && RivGbSample->bLoaded)
                        {
                            const float RivGbPitch = FMath::Clamp(
                                EngProf.GearboxFinalBasePitch + EngProf.GearboxFinalSpeedSlope * Unit(RV.SpeedKph / RS::RivalGbRefKph),
                                PS::SamplePitchMin, PS::SamplePitchMax);
                            RivGbStep = double(RivGbPitch * PitchMul);
                            RivGbGain = CloseProx * PTA::RivalCloseGearboxGain * EngProf.GearboxGainScale
                                * (PS::IntakeMixBase + PS::BfZoneHoodScale * FMath::Max(RV.LoadSmooth, RV.Overrun * 0.75f))
                                * (1.f - PS::LashMonoPosScale * RV.Cut);
                        }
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
                const bool bHasAnyTrans = (bHasRivMech || bHasAnyOneShot || bHasStealFade);

                const bool bHasRivOnLo = (OnSampleLo && OnSampleLo->bLoaded && OnSampleLo->NumFrames >= 4);
                const bool bHasRivOnHi = (OnHi != OnLo && OnSampleHi && OnSampleHi->bLoaded && OnSampleHi->NumFrames >= 4);
                const bool bRivOnLoFast = bHasRivOnLo && (OnStep0 <= double(RS::FastLoopThreshold));
                const bool bRivOnHiFast = bHasRivOnHi && (OnStep1 <= double(RS::FastLoopThreshold));
                const float* RESTRICT RivOnLoBuf = bHasRivOnLo ? OnSampleLo->Left.GetData() : nullptr;
                const int32 RivOnLoN = bHasRivOnLo ? OnSampleLo->NumFrames : 0;
                const double RivOnLoDN = double(RivOnLoN);
                const float* RESTRICT RivOnHiBuf = bHasRivOnHi ? OnSampleHi->Left.GetData() : nullptr;
                const int32 RivOnHiN = bHasRivOnHi ? OnSampleHi->NumFrames : 0;
                const double RivOnHiDN = double(RivOnHiN);
                const bool bUseRivNoseLp = !RV.NoseLp.bBypass;
                const bool bUseRivTurbo = (RivTurboSample && RivTurboSample->bLoaded && RivTurboGain > 0.002f);
                const bool bUseRivGb = (RivGbSample && RivGbSample->bLoaded && RivGbGain > 0.002f);
                const float* RESTRICT RivGbBuf = bUseRivGb ? RivGbSample->Left.GetData() : nullptr;
                const int32 RivGbN = bUseRivGb ? RivGbSample->NumFrames : 0;
                const double RivGbDN = double(RivGbN);
                const bool bUseRivCrackle = (RivCloseCrackleGain > 0.002f);
                const bool bUseRivTire = (RivalTireGain > 0.002f);
                const bool bUseRivKerb = (KerbGain > 0.002f);

                // Audio 2.0 Wave 2.0-A Pillar III: Door-to-Door (< 6.0 m) Close Hero Proximity Low-End Pressure
                // (60-180 Hz +2.0..3.2 dB) & > 1.2 kHz Far-Ear Head-Shadow ILD Attenuation (strictly 0-cost >= 6.0 m).
                namespace D2D = DoorToDoorAcoustics;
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
                        if (IldAtten > 0.004f)
                            IldLpCoef = ComputeOnePoleLpCoef(Rate, D2D::IldHeadShadowHz);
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
                    RV.IldFarEarLp = 0.f;
                }
                const bool bUseNearLow = !RV.NearLowShelf.bBypass;
                const bool bUseIldShadow = (IldAtten > 0.004f);

                for (int32 I = 0; I < Count; ++I)
                {
                    GainL += StepGainL;
                    GainR += StepGainR;
                    RefGain += StepRefGain;

                    RivOrdPhase[0] += RivOrdStep[0];
                    RivOrdPhase[1] += RivOrdStep[1];
                    RivOrdPhase[2] += RivOrdStep[2];
                    RivOrdPhase[3] += RivOrdStep[3];
                    const float CoreS =
                        RivOrdGain[0] * LutTable[RivOrdPhase[0] >> 21] +
                        RivOrdGain[1] * LutTable[RivOrdPhase[1] >> 21] +
                        RivOrdGain[2] * LutTable[RivOrdPhase[2] >> 21] +
                        RivOrdGain[3] * LutTable[RivOrdPhase[3] >> 21];

                    float OnS = 0.f;
                    if (bRivOnLoFast) OnS = ReadLoopMonoFast(RivOnLoBuf, RivOnLoN, RivOnLoDN, RV.Gt3OnPos[OnLo], OnStep0) * OnWLo;
                    else if (bHasRivOnLo) OnS = SampleLoopAntiAliasedMono(*OnSampleLo, RV.Gt3OnPos[OnLo], OnStep0) * OnWLo;
                    if (bRivOnHiFast) OnS += ReadLoopMonoFast(RivOnHiBuf, RivOnHiN, RivOnHiDN, RV.Gt3OnPos[OnHi], OnStep1) * OnWHi;
                    else if (bHasRivOnHi) OnS += SampleLoopAntiAliasedMono(*OnSampleHi, RV.Gt3OnPos[OnHi], OnStep1) * OnWHi;
                    float OffS = 0.f;
                    if (bUseOff)
                    {
                        if (OffSampleLo) OffS = SampleLoopAntiAliasedMono(*OffSampleLo, RV.Gt3OffPos[OffLo], OffStep0) * OffWLo;
                        if (OffHi != OffLo && OffSampleHi) OffS += SampleLoopAntiAliasedMono(*OffSampleHi, RV.Gt3OffPos[OffHi], OffStep1) * OffWHi;
                    }
                    const float EngRaw = (CoreS + OnS * TexWeightOn + OffS * TexWeightOff) * EngGain;
                    const float D = EngRaw * SatDrive;
                    float ContMono = FastTanh(D + SatAsym * D * D) * SatNorm * CutMul;
                    ContMono = RV.ExhaustFormant0.Process(ContMono);
                    ContMono = RV.ExhaustFormant1.Process(ContMono);
                    if (bUseRivNoseLp) ContMono = RV.NoseLp.Process(ContMono);
                    ContMono *= TailpipeOrientScale;
                    if (bUseRivIntake && InSampleLo)
                    {
                        float InS = SampleLoopAntiAliasedMono(*InSampleLo, RV.Gt3IntakePos[InLo], InStep0) * InWLo;
                        if (InSampleHi) InS += SampleLoopAntiAliasedMono(*InSampleHi, RV.Gt3IntakePos[InHi], InStep1) * InWHi;
                        ContMono += InS * RivIntakeGain;
                    }
                    if (bUseRivTurbo)
                        ContMono += SampleLoopAntiAliasedMono(*RivTurboSample, RV.Gt3TurboSpoolPos, RivTurboStep) * RivTurboGain;
                    if (bUseRivGb)
                        ContMono += ReadLoopMonoFast(RivGbBuf, RivGbN, RivGbDN, RV.Gt3GearboxPos, RivGbStep) * RivGbGain;
                    if (bUseRivCrackle)
                        ContMono += FastTanh(RV.CloseCrackleBp.Tick(RV.SprayRng.NextSigned()) * 2.0f) * RivCloseCrackleGain;

                    // Audio 1.2 Pillar 1: Parallel Hero transient priority channel (shift barks, backfires, mech slams)
                    // bypasses continuous pack normalization & gets boosted wall slapback reflections!
                    float TransMono = 0.f;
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
                        ContMono += SampleLoopAntiAliasedMono(Bank->TrackTireSqueal, RV.SquealPos, TireStep) * RivalTireGain;
                    if (bUseRivKerb)
                        ContMono += SampleLoopAntiAliasedMono(Bank->TrackKerbRumble, RV.KerbPos, KerbStep) * KerbGain;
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
                    RV.Itd.Process(Filt, Sp.ItdDelaySamples, Sp.bDelayLeft, ItdL, ItdR);
                    if (bUseIldShadow)
                    {
                        float& FarEar = Sp.bDelayLeft ? ItdL : ItdR;
                        RV.IldFarEarLp += IldLpCoef * (FarEar - RV.IldFarEarLp);
                        FarEar -= (FarEar - RV.IldFarEarLp) * IldAtten;
                    }

                    OutL[I] += ItdL * GainL;
                    OutR[I] += ItdR * GainR;
                    RevSendBuf[I] += Filt * RefGain + (bHasAnyTrans ? (TransMono * TransPackGain * TransWallSendBonus) : 0.f);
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
                    RV.Itd.Process(Filt, Sp.ItdDelaySamples, Sp.bDelayLeft, ItdL, ItdR);

                    OutL[I] += ItdL * GainL;
                    OutR[I] += ItdR * GainR;
                    RevSendBuf[I] += Filt * RefGain;
                }
            }

            // Audio 1.1: Multi-Car Aero Bypass Whoosh (close high-speed rival pass-by air displacement).
            // Routed cleanly to AeroWind bus so it never triggers or muddies RivalPowertrain mud-carve!
            // Zero extra cycles when DistanceM >= 14.0 m or relative passing speed < 10.0 m/s!
            {
                const float PassSpeedMps = FMath::Max(FMath::Abs(Closing), FMath::Abs(RV.SpeedKph - State.SpeedKph) * (1.f / 3.6f));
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
                const int32 OnCount = FMath::Clamp(EngProf.OnCount, 1, FEngineAudioProfile::MaxOnBands);
                const float Rpm = FMath::Clamp(RV.Rpm, EngProf.MinRpm, EngProf.MaxRpm);
                const float Rev = Unit((Rpm - EngProf.RevBaseRpm) / FMath::Max(EngProf.RevSpanRpm, 1.f));
                int32 OnHi = OnCount - 1;
                for (int32 I = 0; I < OnCount; ++I) { if (Rpm <= EngProf.OnRpms[I]) { OnHi = I; break; } }
                const int32 OnLo = FMath::Max(0, OnHi - 1);
                const float OnSpan = FMath::Max(EngProf.OnRpms[OnHi] - EngProf.OnRpms[OnLo], 1.f);
                const float OnAlpha = (OnLo == OnHi) ? 0.f : Unit((Rpm - EngProf.OnRpms[OnLo]) / OnSpan);
                const float OnWLo = FMath::Cos(OnAlpha * PS::HalfPi);
                const float OnWHi = FMath::Sin(OnAlpha * PS::HalfPi);
                const double OnStep0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnLo], 1.f), RS::RivalMidPitchMin, RS::RivalMidPitchMax) * PitchMul);
                const double OnStep1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnHi], 1.f), RS::RivalMidPitchMin, RS::RivalMidPitchMax) * PitchMul);

                const FSample* OnSampleLo = Bank->GetSample(EngProf.OnSamples[OnLo]);
                const FSample* OnSampleHi = Bank->GetSample(EngProf.OnSamples[OnHi]);

                const float IdleFloor = EngProf.IdleFloorBase + EngProf.IdleFloorRise * FMath::SmoothStep(EngProf.MinRpm, PS::IdleSmoothHiRpm, Rpm);
                const float RpmBuild = EngProf.RpmBuildBase + EngProf.RpmBuildScale * FMath::Pow(Rev, EngProf.RpmBuildExp);
                const float LoadBoost = EngProf.LoadBoostBase + EngProf.LoadBoostScale * RV.LoadSmooth;
                const float CutMul = (1.f - EngProf.ShiftCutDepth * RS::RivalMidCutScale * RV.Cut) * (1.f - RS::RivalMidOverrunCut * RV.Overrun);
                const float EngGain = (IdleFloor + RpmBuild * LoadBoost) * EngProf.MasterEngineGain * CutMul * MidOrientGain;

                if (RV.LastMidFieldProfile != RV.Profile)
                {
                    const PTA::FTier2SignatureSpec T2Spec = PTA::GetTier2SignatureSpec(RV.Profile);
                    RV.MidFieldFormant.Reset();
                    RV.MidFieldFormant.SetPeaking(Rate, T2Spec.FormantHz, T2Spec.FormantQ, T2Spec.FormantGainDb);
                    RV.LastMidFieldProfile = RV.Profile;
                }
                const float HalfOrderHz = (Rpm / PTA::FourStrokeRpmToHalfOrderHz) * RV.Detune * RV.Doppler;
                const float BloomEnv = Unit(RV.LoadSmooth) * (1.f - PS::SnapRevSpan * RV.Overrun);
                const float NyqLo = PTA::NyquistFadeLoRatio * Rate;
                const float NyqSpan = FMath::Max(PTA::NyquistFadeSpanRatio * Rate, RS::DefaultDistM);
                const int32 OrdIdx0 = 0;
                const int32 OrdIdx1 = (EngProf.Orders.BaseWeight[2] > EngProf.Orders.BaseWeight[1]) ? 2 : 1;
                auto EvalTier2OrdGain = [&](int32 K) -> float
                {
                    const float Hz = HalfOrderHz * float(EngProf.Orders.Order2x[K]);
                    const float Aa = (Hz <= NyqLo) ? 1.f : Unit((NyqLo + NyqSpan - Hz) / NyqSpan);
                    const float Lw = FMath::Lerp(EngProf.Orders.LowLoadScale[K], 1.f, BloomEnv);
                    const float Rw = FMath::Max(0.15f, 1.f + EngProf.Orders.RevBoost[K] * Rev);
                    return EngProf.Orders.BaseWeight[K] * Lw * Rw * Aa * RS::RivalMidCoreNorm * PTA::Tier2CoreMixWeight;
                };
                const double T2CrankInc = 0.5 * (double(Rpm) / 60.0) * double(Dt) * double(RV.Detune * RV.Doppler);
                const uint32 T2Start32 = uint32(RV.Gt3CrankPhase720 * 4294967296.0);
                const uint32 T2Step32 = uint32(T2CrankInc * 4294967296.0 + 0.5);
                uint32 T2Ph0 = T2Start32 * uint32(EngProf.Orders.Order2x[OrdIdx0]) + EngProf.Orders.PhaseOffset[OrdIdx0] + 0x00100000u;
                uint32 T2Ph1 = T2Start32 * uint32(EngProf.Orders.Order2x[OrdIdx1]) + EngProf.Orders.PhaseOffset[OrdIdx1] + 0x00100000u;
                const uint32 T2St0 = T2Step32 * uint32(EngProf.Orders.Order2x[OrdIdx0]);
                const uint32 T2St1 = T2Step32 * uint32(EngProf.Orders.Order2x[OrdIdx1]);
                const float T2G0 = EvalTier2OrdGain(OrdIdx0);
                const float T2G1 = EvalTier2OrdGain(OrdIdx1);
                const float* RESTRICT LutTable = GSineLut2048.Table;

                const bool bMidUseNose = (MidNose > PS::LegacyPopPitchJitter);
                const float MidNoseWet = MidNose * RS::RivalMidNoseWetScale;
                const bool bT2Lo = (OnSampleLo && OnSampleLo->bLoaded && OnSampleLo->NumFrames >= 4);
                const bool bT2Hi = (OnHi != OnLo && OnSampleHi && OnSampleHi->bLoaded && OnSampleHi->NumFrames >= 4);
                const float* RESTRICT T2LoBuf = bT2Lo ? OnSampleLo->Left.GetData() : nullptr;
                const int32 T2LoN = bT2Lo ? OnSampleLo->NumFrames : 0;
                const double T2LoDN = double(T2LoN);
                const float* RESTRICT T2HiBuf = bT2Hi ? OnSampleHi->Left.GetData() : nullptr;
                const int32 T2HiN = bT2Hi ? OnSampleHi->NumFrames : 0;
                const double T2HiDN = double(T2HiN);
                for (int32 I = 0; I < Count; ++I)
                {
                    GainL += StepGainL;
                    GainR += StepGainR;
                    RefGain += StepRefGain;

                    T2Ph0 += T2St0;
                    T2Ph1 += T2St1;
                    const float Core2 = T2G0 * LutTable[T2Ph0 >> 21] + T2G1 * LutTable[T2Ph1 >> 21];

                    float OnS = bT2Lo ? ReadLoopMonoFast(T2LoBuf, T2LoN, T2LoDN, RV.Gt3OnPos[OnLo], OnStep0) * OnWLo : 0.f;
                    if (bT2Hi) OnS += ReadLoopMonoFast(T2HiBuf, T2HiN, T2HiDN, RV.Gt3OnPos[OnHi], OnStep1) * OnWHi;
                    float Sig = (Core2 + OnS * PTA::Tier2SampleMixWeight) * EngGain;
                    Sig = RV.MidFieldFormant.Process(Sig);
                    if (bMidUseNose)
                    {
                        RV.MidFieldNoseLp += MidNoseLpCoef * (Sig - RV.MidFieldNoseLp);
                        Sig += MidNoseWet * (RV.MidFieldNoseLp - Sig);
                    }
                    RV.AirLp += AirCoef * (Sig - RV.AirLp);
                    const float Filt = RV.AirLp;
                    float ItdL = Filt, ItdR = Filt;
                    RV.Itd.Process(Filt, Sp.ItdDelaySamples, Sp.bDelayLeft, ItdL, ItdR);
                    OutL[I] += ItdL * GainL;
                    OutR[I] += ItdR * GainR;
                    RevSendBuf[I] += Filt * RefGain;
                }
                RV.Gt3CrankPhase720 += T2CrankInc * double(Count);
                RV.Gt3CrankPhase720 -= FMath::FloorToDouble(RV.Gt3CrankPhase720);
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
                    RV.Itd.Process(Filt, Sp.ItdDelaySamples, Sp.bDelayLeft, ItdL, ItdR);
                    OutL[I] += ItdL * GainL;
                    OutR[I] += ItdR * GainR;
                    RevSendBuf[I] += Filt * RefGain;
                }
            }
        }
    }
}
}
