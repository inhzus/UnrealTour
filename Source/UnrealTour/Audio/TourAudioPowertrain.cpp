#include "TourSound.h"

namespace TourSound
{
using namespace TourAudio;

void FVoice::RenderEgoPowertrainSubBlock(int32 Count)
{
    if (State.Profile == EVehicleProfile::EV_SU7Ultra)
        RenderEvPowertrainSubBlock(Count);
    else
        RenderGt3PowertrainSubBlock(Count);

    // Wave 3 (1): 64-tap short FIR cabin / exhaust impulse-response convolution (Ego bus only, SIMD, RMS-neutral).
    const float HoodAmt = Unit(State.Hood);
    if (PowertrainDsp.LastFirProfile != State.Profile || FMath::Abs(HoodAmt - PowertrainDsp.LastFirHood) > 0.015f)
    {
        if (PowertrainDsp.LastFirProfile != State.Profile)
            PowertrainDsp.FirConvolver.Reset();
        PowertrainDsp.FirConvolver.SetKernel(State.Profile, HoodAmt);
        PowertrainDsp.LastFirProfile = State.Profile;
        PowertrainDsp.LastFirHood = HoodAmt;
    }

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    PowertrainDsp.FirConvolver.ProcessBlock(EgoBus.BufL, EgoBus.BufR, Count);

    // Wave 3 / Monza: Trackside barrier / concrete pit-wall close-range slapback early reflection
    // (4-64 ms feed-forward tap in 4096-sample ring, 600-4500 Hz bandpass, exact 0.0 & zero CPU in open track >= WallMaxDistM).
    const float SafeWallDistM = FMath::IsFinite(State.WallDistanceM) ? FMath::Max(State.WallDistanceM, 0.25f) : 100.f;
    const float MaxWallDistM = FMath::IsFinite(State.WallMaxDistM)
        ? FMath::Clamp(State.WallMaxDistM, WallSlapbackMaxDistM, 12.0f) : WallSlapbackMaxDistM;
    const float ReflScale = FMath::IsFinite(State.WallReflScale)
        ? FMath::Clamp(State.WallReflScale, 0.25f, 2.0f) : 1.f;
    const bool bNearWall = (SafeWallDistM < MaxWallDistM);
    float TargetSlapGain = 0.f;
    if (bNearWall)
    {
        const float Prox = Unit(1.f - SafeWallDistM / MaxWallDistM);
        // Preserve exact Wave 3 quadratic proximity curve on default 6 m corridors; use slightly shallower
        // acoustic 1/d rolloff on extended 10 m concrete pit walls so 8 m Monza pit-wall slapback stays vivid.
        const float ProxEnv = (MaxWallDistM > WallSlapbackMaxDistM + 0.01f)
            ? FMath::Pow(Prox, 1.35f)
            : (Prox * Prox);
        TargetSlapGain = ProxEnv * 0.26f * ReflScale * FMath::Lerp(1.f, 0.55f, HoodAmt);
    }

    const float SubDt = Dt * float(Count);
    const float SlapCoef = 1.f - FMath::Exp(-SubDt * 24.f);
    const float PrevGainL = PowertrainDsp.WallSlapGainL;
    const float PrevGainR = PowertrainDsp.WallSlapGainR;
    const float PrevDelay = PowertrainDsp.WallSlapDelaySamples;

    PowertrainDsp.WallSlapGain += SlapCoef * (TargetSlapGain - PowertrainDsp.WallSlapGain);
    if (!bNearWall && PowertrainDsp.WallSlapGain < 1.e-4f)
    {
        PowertrainDsp.WallSlapGain = 0.f;
        PowertrainDsp.WallSlapGainL = 0.f;
        PowertrainDsp.WallSlapGainR = 0.f;
        PowertrainDsp.WallSlapback.ClearIfDirty();
    }
    else if (PowertrainDsp.WallSlapGain > 0.f || PrevGainL > 0.f || PrevGainR > 0.f)
    {
        // Physical round-trip delay 2*d / 343 m/s up to 64 ms (~11 m wall).
        // Freeze delay tap while fading out on wall exit (!bNearWall) or sudden outward jump to eliminate pitch chirp.
        if (bNearWall)
        {
            const float TargetDelayMs = FMath::Clamp((2.f * SafeWallDistM / 343.f) * 1000.f,
                WallSlapbackMinDelayMs, WallSlapbackExtendedMaxDelayMs);
            const float TargetDelaySamples = FMath::Clamp(TargetDelayMs * 0.001f * Rate, 16.f, float(FWallSlapbackDelay::BufSize - 8));
            if (!PowertrainDsp.WallSlapback.bDirty)
            {
                PowertrainDsp.WallSlapDelaySamples = TargetDelaySamples;
            }
            else
            {
                const bool bSuddenOutwardExit = (TargetDelaySamples > PowertrainDsp.WallSlapDelaySamples + 144.f)
                    && (TargetSlapGain < PowertrainDsp.WallSlapGain * 0.5f);
                if (!bSuddenOutwardExit)
                {
                    PowertrainDsp.WallSlapDelaySamples += SlapCoef * (TargetDelaySamples - PowertrainDsp.WallSlapDelaySamples);
                }
            }
        }

        const float SafePan = FMath::Clamp(FMath::IsFinite(State.WallPan) ? State.WallPan : 0.f, -1.f, 1.f);
        const float Theta = (SafePan * 0.72f + 1.f) * 0.25f * UE_PI;
        const float NextGainL = PowertrainDsp.WallSlapGain * FMath::Cos(Theta) * 1.41421356f;
        const float NextGainR = PowertrainDsp.WallSlapGain * FMath::Sin(Theta) * 1.41421356f;
        PowertrainDsp.WallSlapGainL = NextGainL;
        PowertrainDsp.WallSlapGainR = NextGainR;

        PowertrainDsp.WallSlapback.ProcessBlock(
            EgoBus.BufL, EgoBus.BufR, Count, Rate,
            PowertrainDsp.WallSlapback.bDirty ? PrevDelay : PowertrainDsp.WallSlapDelaySamples,
            PowertrainDsp.WallSlapDelaySamples,
            PrevGainL, NextGainL, PrevGainR, NextGainR);
    }
}

void FVoice::RenderGt3PowertrainSubBlock(int32 Count)
{
    const FEngineAudioProfile& EngProf = GetEngineAudioProfile(State.Profile);
    const int32 OnCount = FMath::Clamp(EngProf.OnCount, 1, FEngineAudioProfile::MaxOnBands);
    const int32 OffCount = FMath::Clamp(EngProf.OffCount, 1, FEngineAudioProfile::MaxOffBands);
    const float SubDt = Dt * float(Count);
    const float SubFast = 1.f - FMath::Exp(-SubDt * 140.f);
    const float SubSlow = 1.f - FMath::Exp(-SubDt * 26.f);

    // Precompute stationary per-car formant bank & perspective filter coefficients ONLY on profile change.
    if (PowertrainDsp.LastProfile != State.Profile)
    {
        for (int32 FIdx = 0; FIdx < FEngineAudioProfile::NumFormants; ++FIdx)
        {
            PowertrainDsp.Formants[FIdx].Reset();
            PowertrainDsp.Formants[FIdx].SetPeaking(Rate,
                EngProf.Formants[FIdx].Hz, EngProf.Formants[FIdx].Q, EngProf.Formants[FIdx].GainDb);
        }
        PowertrainDsp.ExhaustLp.Reset();
        PowertrainDsp.ThroatLp.Reset();
        PowertrainDsp.CabinLp.Reset();
        PowertrainDsp.CabinLp.SetLowPass(Rate, EngProf.CabinLpHz, 0.7071f);
        PowertrainDsp.CabinRes.Reset();
        PowertrainDsp.IntakeBp.Reset();
        PowertrainDsp.IntakeBp.SetBandPass(Rate, EngProf.IntakeBandLoHz, EngProf.IntakeBandHiHz);
        PowertrainDsp.TurboAirBp.Reset();
        if (EngProf.bTurbocharged && EngProf.TurboAirGain > 0.001f)
            PowertrainDsp.TurboAirBp.SetBandPass(Rate, EngProf.TurboAirBandLoHz, EngProf.TurboAirBandHiHz);
        else
            PowertrainDsp.TurboAirBp.SetBypass();

        PowertrainDsp.LastExhaustLpHz = -1.f;
        PowertrainDsp.LastThroatHz = -1.f;
        PowertrainDsp.LastCabinResDb = -100.f;
        PowertrainDsp.LastProfile = State.Profile;
    }

    const float Rpm = FMath::Clamp(State.Rpm, EngProf.MinRpm, EngProf.MaxRpm);
    const float Rev = Unit((Rpm - EngProf.RevBaseRpm) / FMath::Max(EngProf.RevSpanRpm, 1.f));
    const float Thr = Unit(State.Throttle);
    // Fast instantaneous throttle tracker (~7 ms response) drives dedicated intake throttle-snap before RPM climbs!
    FastThrottle += SubFast * (Unit(FMath::Max(RawThrottle, 0.78f * Blip)) - FastThrottle);
    const float TargetLoad = Unit(Thr * (0.88f + 0.20f * FMath::Max(State.ForwardG, 0.f)) + 0.78f * Blip);
    LoadSmooth += SubSlow * (TargetLoad - LoadSmooth);
    const float OverrunWant = Unit((Rev - 0.12f) * 1.9f) * Unit(1.f - 3.8f * Thr);
    Overrun += SubSlow * (OverrunWant - Overrun);
    const float RateScale = 48000.f / Rate;

    // Distinct per-car ECU rev-limiter (single ignition-recovery edge + mild relief after > 0.4 s sustained limiter).
    const bool bLimWant = State.bPhysicsGearbox ? State.bPhysicsLimiter :
        (RawTach >= State.RedlineRpm - 120.f && RawThrottle > 0.55f);
    if (bLimWant)
    {
        LimiterHoldSec = FMath::Min(LimiterHoldSec + SubDt, 10.f);
        const float SustainedT = Unit((LimiterHoldSec - 0.40f) / 0.80f);
        const float LimPopGain = FMath::Lerp(0.60f, 0.44f, SustainedT);
        const float LimPopCooldown = EngProf.LimiterPopCooldownSec * FMath::Lerp(1.0f, 1.85f, SustainedT);

        LimiterPhase += SubDt * (EngProf.LimiterBaseHz + EngProf.LimiterRevHz * Rev);
        if (LimiterPhase >= 1.f) LimiterPhase -= FMath::FloorToFloat(LimiterPhase);
        const bool bCut = LimiterPhase < EngProf.LimiterDutyCycle;
        // Fire exclusively on ignition-recovery edge (!bCut && bLimiterCutting) to avoid 2x buzz & limiter pumping.
        if (!bCut && bLimiterCutting && PopCooldown <= 0.f)
        {
            if (Rng.NextUnit() < EngProf.LimiterPopRate)
            {
                TriggerEgoOneShot(EngProf.ExhaustPopGroup, 1.04f + 0.12f * Rng.NextSigned(), LimPopGain, 0.62f);
            }
            PopCooldown = LimPopCooldown;
        }
        bLimiterCutting = bCut;
    }
    else
    {
        LimiterPhase = 0.f;
        bLimiterCutting = false;
        LimiterHoldSec = FMath::Max(0.f, LimiterHoldSec - SubDt * 3.f);
    }
    LimiterCut += SubFast * ((bLimiterCutting ? 1.f : 0.f) - LimiterCut);

    // Physics-driven shift cut & auto-blip one-shot triggers (edge-detected from raw Target.PhysicsShiftCut / PhysicsBlip
    // for exact 1:1 5/5 parity with TourExhaustBackfire across 60 & 120 fps rapid 6->1 cascades).
    const float EdgeCut = State.bPhysicsGearbox ? RawCut : Cut;
    if (EdgeCut > 0.48f) bCutEngaged = true;
    else if (bCutEngaged && EdgeCut < 0.22f)
    {
        bCutEngaged = false;
        if (State.bPhysicsGearbox)
            TriggerEgoOneShot(EngProf.UpshiftBarkGroup, 0.94f + 0.14f * Rev, 0.82f, 0.82f);
        else if (Thr > 0.25f)
            TriggerEgoOneShot(EngProf.ExhaustPopGroup, 0.98f + 0.10f * Rng.NextSigned(), 0.58f, 0.55f);

        // Twin-turbo upshift pressure-release flutter on high-boost shift cut.
        if (EngProf.bTurbocharged && TurboBoost > 0.48f && TurboFlutterCooldown <= 0.f)
        {
            TriggerEgoOneShot(EngProf.WastegateFlutterGroup, 0.96f + 0.14f * TurboBoost,
                EngProf.TurboFlutterShiftGain * TurboBoost, 0.62f);
            TurboFlutterCooldown = 0.26f;
        }
    }

    if (State.bPhysicsGearbox)
    {
        if (RawBlip > 0.35f && !bBlipEngaged)
        {
            bBlipEngaged = true;
            TriggerEgoOneShot(EngProf.DownshiftBlipGroup, 0.92f + 0.14f * Rev, 0.78f, 0.80f);
            ++EgoDownshiftBlipTriggers;
        }
        else if (RawBlip < 0.12f)
        {
            bBlipEngaged = false;
        }
    }

    // Occasional overrun exhaust pops on high-RPM lift-off (suppressed during active ignition shift-cut,
    // and physically attenuated behind the cabin in Hood view).
    PopCooldown = FMath::Max(0.f, PopCooldown - SubDt);
    if (Overrun > 0.22f && Thr < 0.18f && Cut < 0.25f && PopCooldown <= 0.f)
    {
        const float Prob = (0.65f + 2.2f * Overrun + 1.6f * Lift) * EngProf.ExhaustPopProbScale * SubDt;
        if (Rng.NextUnit() < Prob)
        {
            const float HoodPopScale = FMath::Lerp(1.f,
                FMath::Clamp((1.f - EngProf.RearExhaustHoodAtten) * EngProf.HoodMakeupGain * 1.4f, 0.25f, 0.85f),
                Unit(State.Hood));
            const float PopParity = FMath::Clamp(EngProf.EgoFormantMakeupGain * 1.15f, 0.45f, 1.0f);
            TriggerEgoOneShot(EngProf.ExhaustPopGroup, 0.86f + 0.28f * Rev + 0.08f * Rng.NextSigned(),
                (0.42f + 0.28f * Overrun) * HoodPopScale * PopParity, 0.50f);
            PopCooldown = 0.11f + 0.14f * FMath::Abs(Rng.NextSigned());
        }
    }
    Lift *= FMath::Max(0.f, 1.f - 2.8f * SubDt);

    // Firing-frequency coupled combustion cycle micro-roughness (updated at 1/4 sample rate = 12 kHz;
    // since FiringHz <= 520 Hz, 12 kHz control rate is >23x oversampled and cuts inner-loop overhead!).
    const float FiringHz = FMath::Clamp(Rpm * EngProf.PrimaryFiringOrder / 60.f, 20.f, 520.f);
    const float RoughDt = Dt * 4.f;
    const float RoughCoef = 1.f - FMath::Exp(-2.f * UE_PI * FiringHz * RoughDt);
    const float ImepCoef = 1.f - FMath::Exp(-2.f * UE_PI * (14.f + 16.f * Rev) * RoughDt);
    const double PitchJitter = 1.0 + double(EngProf.RoughnessPitchDepth * PowertrainDsp.ImepLp);

    // Hoist RPM band lookup, playback pitch steps & dynamic envelope once per 32-sample sub-block.
    int32 OnHi = OnCount - 1;
    for (int32 I = 0; I < OnCount; ++I)
    {
        if (Rpm <= EngProf.OnRpms[I]) { OnHi = I; break; }
    }
    const int32 OnLo = FMath::Max(0, OnHi - 1);
    const float OnSpan = FMath::Max(EngProf.OnRpms[OnHi] - EngProf.OnRpms[OnLo], 1.f);
    const float OnAlpha = (OnLo == OnHi) ? 0.f : Unit((Rpm - EngProf.OnRpms[OnLo]) / OnSpan);
    const float OnWLo = FMath::Cos(OnAlpha * 0.5f * UE_PI);
    const float OnWHi = FMath::Sin(OnAlpha * 0.5f * UE_PI);
    const double OnPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnLo], 1.f), 0.55f, 1.45f)) * double(RateScale) * PitchJitter;
    const double OnPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnHi], 1.f), 0.55f, 1.45f)) * double(RateScale) * PitchJitter;

    const float PartOff = FMath::Pow(Unit(1.f - LoadSmooth), 1.35f) * 0.62f * Unit((Rpm - 1450.f) / 1500.f);
    const float OffMix = Unit(FMath::Max(Overrun * 0.94f, PartOff));
    const bool bUseOff = (OffMix > 0.01f);
    int32 OffHi = OffCount - 1;
    int32 OffLo = 0;
    float OffWLo = 1.f, OffWHi = 0.f;
    double OffPitch0 = 1.0, OffPitch1 = 1.0;
    if (bUseOff)
    {
        for (int32 I = 0; I < OffCount; ++I)
        {
            if (Rpm <= EngProf.OffRpms[I]) { OffHi = I; break; }
        }
        OffLo = FMath::Max(0, OffHi - 1);
        const float OffSpan = FMath::Max(EngProf.OffRpms[OffHi] - EngProf.OffRpms[OffLo], 1.f);
        const float OffAlpha = (OffLo == OffHi) ? 0.f : Unit((Rpm - EngProf.OffRpms[OffLo]) / OffSpan);
        OffWLo = FMath::Cos(OffAlpha * 0.5f * UE_PI);
        OffWHi = FMath::Sin(OffAlpha * 0.5f * UE_PI);
        OffPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffLo], 1.f), 0.55f, 1.45f)) * double(RateScale) * PitchJitter;
        OffPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffHi], 1.f), 0.55f, 1.45f)) * double(RateScale) * PitchJitter;
    }

    const FSample* OnSampleLo = Bank->GetSample(EngProf.OnSamples[OnLo]);
    const FSample* OnSampleHi = Bank->GetSample(EngProf.OnSamples[OnHi]);
    const FSample* OffSampleLo = bUseOff ? Bank->GetSample(EngProf.OffSamples[OffLo]) : nullptr;
    const FSample* OffSampleHi = bUseOff ? Bank->GetSample(EngProf.OffSamples[OffHi]) : nullptr;
    const FSample* GbSample = Bank->GetSample(EngProf.GearboxSample);

    // Wave 2: Dedicated throttle-coupled intake stem band lookup (1 interpolated stereo pair per ego voice).
    const int32 IntakeCount = FMath::Clamp(EngProf.IntakeCount, 0, FEngineAudioProfile::MaxIntakeBands);
    int32 InHi = FMath::Max(0, IntakeCount - 1);
    int32 InLo = 0;
    float InWLo = 1.f, InWHi = 0.f;
    double InPitch0 = 1.0, InPitch1 = 1.0;
    const FSample* InSampleLo = nullptr;
    const FSample* InSampleHi = nullptr;
    if (IntakeCount > 0)
    {
        for (int32 I = 0; I < IntakeCount; ++I)
        {
            if (Rpm <= EngProf.IntakeRpms[I]) { InHi = I; break; }
        }
        InLo = FMath::Max(0, InHi - 1);
        const float InSpan = FMath::Max(EngProf.IntakeRpms[InHi] - EngProf.IntakeRpms[InLo], 1.f);
        const float InAlpha = (InLo == InHi) ? 0.f : Unit((Rpm - EngProf.IntakeRpms[InLo]) / InSpan);
        InWLo = FMath::Cos(InAlpha * 0.5f * UE_PI);
        InWHi = FMath::Sin(InAlpha * 0.5f * UE_PI);
        InPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.IntakeRpms[InLo], 1.f), 0.55f, 1.50f)) * double(RateScale) * PitchJitter;
        InPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.IntakeRpms[InHi], 1.f), 0.55f, 1.50f)) * double(RateScale) * PitchJitter;
        InSampleLo = Bank->GetSample(EngProf.IntakeSamples[InLo]);
        InSampleHi = (InHi != InLo) ? Bank->GetSample(EngProf.IntakeSamples[InHi]) : nullptr;
    }

    const float OnWeight = FMath::Cos(OffMix * 0.5f * UE_PI);
    const float OffWeight = FMath::Sin(OffMix * 0.5f * UE_PI) * FMath::Lerp(1.f, EngProf.OffLoadGainScale, Overrun);

    const float IdleFloor = EngProf.IdleFloorBase + EngProf.IdleFloorRise * FMath::SmoothStep(EngProf.MinRpm, 1800.f, Rpm);
    const float RpmBuild = EngProf.RpmBuildBase + EngProf.RpmBuildScale * FMath::Pow(Rev, EngProf.RpmBuildExp);
    const float LoadBoost = EngProf.LoadBoostBase + EngProf.LoadBoostScale * LoadSmooth;
    const float SustainedLimRelief = FMath::Lerp(1.0f, 0.86f, Unit((LimiterHoldSec - 0.40f) / 0.80f));
    const float CutMul = (1.f - 0.68f * Cut) * (1.f - EngProf.LimiterCutDepth * SustainedLimRelief * LimiterCut);
    const float EngGain = (IdleFloor + RpmBuild * LoadBoost) * CutMul * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;

    const float SatDrive = 1.f + LoadSmooth * (EngProf.SatDriveBase + EngProf.SatDriveRev * Rev);
    const float SatAsym = EngProf.SatAsym * LoadSmooth * (0.40f + 0.60f * Rev);
    const float SatNorm = 1.f / (1.f + 0.36f * (SatDrive - 1.f));

    // Gear-ratio-coupled straight-cut sequential gearbox whine (SpeedNorm expanded 280 -> 320 kph + subtle pitch drift).
    const bool bUseGearbox = (State.Gear > 0 && State.SpeedKph > 4.f && GbSample != nullptr);
    double GbStep = 0.0;
    float GbGain = 0.f;
    const double MechPitchMod = 1.0 + 0.65 * (PitchJitter - 1.0);
    if (bUseGearbox)
    {
        const float SpeedNorm = Unit(State.SpeedKph / 320.f);
        const int32 GearIdx = FMath::Clamp(State.Gear - 1, 0, 5);
        const float PhysRatio = FMath::Max(EngProf.GearRatios[GearIdx], 0.5f);
        const float RatioPitchOffset = FMath::Pow(1.48f / PhysRatio, 0.36f);
        const float GearStepFactor = FMath::Clamp(
            (EngProf.GearboxGearBase + EngProf.GearboxGearStep * float(State.Gear)) * (0.55f + 0.45f * RatioPitchOffset),
            0.62f, 1.38f);
        const float GbPitch = FMath::Clamp((EngProf.GearboxPitchBase + EngProf.GearboxPitchSpeed * SpeedNorm) * GearStepFactor, 0.35f, 2.65f);
        GbStep = double(GbPitch) * double(RateScale) * MechPitchMod;
        const float GbLoad = 0.24f + 0.76f * FMath::Max(LoadSmooth, Overrun * 0.40f);
        GbGain = Unit(State.SpeedKph / 28.f) * (0.16f + 0.28f * SpeedNorm) * GbLoad
            * (1.f + EngProf.GearboxHoodBoost * State.Hood) * EngProf.GearboxGainScale;
    }

    // Twin-turbocharger boost pressure (wired from physics TourModeAudio!), continuous compressor spool,
    // bandpass turbulent compressor air rush & distinct wastegate flutter cadence.
    // Skipped completely for NA profiles (Huracan V10, Porsche 992 Flat-6, Mercedes-AMG V8 -> 0 extra cycles).
    const FSample* TurboSample = nullptr;
    double TurboStep = 0.0;
    float TurboGain = 0.f;
    float TurboAirOutGain = 0.f;
    if (EngProf.bTurbocharged)
    {
        float TargetBoost = 0.f;
        if (State.TurboBoost >= 0.f && FMath::IsFinite(State.TurboBoost))
        {
            TargetBoost = Unit(State.TurboBoost);
        }
        else
        {
            const float ExhaustFlow = FMath::SmoothStep(EngProf.TurboSpoolMinRpm, EngProf.TurboSpoolFullRpm, Rpm);
            const float ThrDemand = 0.12f + 0.88f * FMath::Max(Thr, 0.55f * Blip);
            TargetBoost = Unit(ExhaustFlow * ThrDemand * (1.f - 0.52f * Cut));
        }
        const float Tau = (TargetBoost >= TurboBoost) ? EngProf.TurboSpoolTauSec : EngProf.TurboDumpTauSec;
        const float BoostAlpha = 1.f - FMath::Exp(-SubDt / FMath::Max(Tau, 0.01f));
        PrevTurboBoost = TurboBoost;
        TurboBoost += BoostAlpha * (TargetBoost - TurboBoost);

        TurboFlutterCooldown = FMath::Max(0.f, TurboFlutterCooldown - SubDt);
        if (PrevTurboBoost > 0.40f && Thr < 0.18f && TurboFlutterCooldown <= 0.f)
        {
            const float FlutterPitch = 0.90f + 0.22f * PrevTurboBoost + 0.05f * Rng.NextSigned();
            const float FlutterGain = EngProf.TurboFlutterGain * FMath::SmoothStep(0.32f, 0.95f, PrevTurboBoost);
            TriggerEgoOneShot(EngProf.WastegateFlutterGroup, FlutterPitch, FlutterGain, 0.72f);
            TurboFlutterCooldown = 0.38f;
        }

        TurboSample = Bank->GetSample(EngProf.TurboSpoolSample);
        if (TurboSample && TurboBoost > 0.04f)
        {
            const float TurboPitch = FMath::Lerp(EngProf.TurboPitchMin, EngProf.TurboPitchMax,
                Unit(0.35f * Rev + 0.65f * TurboBoost));
            TurboStep = double(FMath::Clamp(TurboPitch, 0.55f, 1.95f)) * double(RateScale) * MechPitchMod;
            const float BoostEnv = FMath::SmoothStep(0.08f, 0.95f, TurboBoost)
                * (0.42f + 0.58f * LoadSmooth)
                * (1.f + EngProf.TurboHoodBoost * State.Hood);
            TurboGain = BoostEnv * EngProf.TurboSpoolGain;
            TurboAirOutGain = BoostEnv * EngProf.TurboAirGain;
        }
    }
    else
    {
        TurboBoost = 0.f;
        PrevTurboBoost = 0.f;
    }

    // Sub-block dynamic filter updates (recomputed only when parameter shifts > threshold -> minimal CPU!).
    const float TargetExhaustLpHz = FMath::Max(1150.f, EngProf.ExhaustLpBaseHz - TurboBoost * EngProf.ExhaustLpBoostDropHz);
    if (FMath::Abs(TargetExhaustLpHz - PowertrainDsp.LastExhaustLpHz) > 35.f)
    {
        PowertrainDsp.ExhaustLp.SetLowPass(Rate, TargetExhaustLpHz, EngProf.ExhaustLpQ);
        PowertrainDsp.LastExhaustLpHz = TargetExhaustLpHz;
    }

    const float ThroatOpenCurve = FMath::Pow(Unit(LoadSmooth), 0.72f);
    const float TargetThroatHz = FMath::Lerp(
        EngProf.ThroatClosedHz * (1.f - 0.28f * Overrun),
        EngProf.ThroatOpenHz,
        ThroatOpenCurve);
    if (FMath::Abs(TargetThroatHz - PowertrainDsp.LastThroatHz) > 30.f)
    {
        if (TargetThroatHz >= 9500.f)
            PowertrainDsp.ThroatLp.SetBypass();
        else
            PowertrainDsp.ThroatLp.SetLowPass(Rate, TargetThroatHz, 0.82f);
        PowertrainDsp.LastThroatHz = TargetThroatHz;
    }

    const float HoodAmt = Unit(State.Hood);
    const float TargetCabinResDb = EngProf.CabinResDb * HoodAmt;
    if (FMath::Abs(TargetCabinResDb - PowertrainDsp.LastCabinResDb) > 0.12f)
    {
        PowertrainDsp.CabinRes.SetPeaking(Rate, EngProf.CabinResHz, EngProf.CabinResQ, TargetCabinResDb);
        PowertrainDsp.LastCabinResDb = TargetCabinResDb;
    }

    const float ExhaustRearScale = 1.f - EngProf.RearExhaustHoodAtten * HoodAmt;
    const float CabinBlend = EngProf.CabinLpWet * HoodAmt;
    const float IntakeMix = HoodAmt * EngProf.IntakePresence * (0.28f + 0.55f * EngProf.IntakeLoadBoost * LoadSmooth);
    const float HoodOutScale = FMath::Lerp(1.f, EngProf.HoodMakeupGain, HoodAmt);
    const float RoughDepth = EngProf.RoughnessAmpDepth * (1.25f - 0.35f * LoadSmooth);
    const float FarRoll = 1.f - 0.18f * Unit(State.Far);

    // Non-linear instantaneous throttle-opening curve for dedicated Wave 2 intake stem layer.
    const float IntakeOpen = EngProf.IntakeMinFloor
        + (1.f - EngProf.IntakeMinFloor) * FMath::Pow(Unit(FastThrottle), EngProf.IntakeThrottleExp);
    const float IntakePersp = FMath::Lerp(EngProf.IntakeChaseGain, EngProf.IntakeHoodGain, HoodAmt);
    const float IntakeStemGain = IntakeOpen * IntakePersp * (0.36f + 0.64f * FMath::Pow(Rev, 0.65f))
        * CutMul * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;
    const bool bUseIntakeStem = (InSampleLo != nullptr && IntakeStemGain > 0.001f);

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    // Consolidated AmbienceReverbBus wet send: matches bone-dry Hood (0.0), minimal Close (0.08),
    // and ambient Far (0.56 * FarRoll).
    EgoBus.ReverbSend = GetReflectWet() * FarRoll;

    const bool bUseHood = (HoodAmt > 0.001f);
    const bool bUseTurbo = (TurboSample != nullptr && TurboGain > 0.001f);
    const bool bUseTurboAir = (bUseTurbo && TurboAirOutGain > 0.001f);
    float Breath = 1.f + RoughDepth * (0.60f * PowertrainDsp.RoughLp2 + 0.40f * PowertrainDsp.ImepLp);
    float MechBreath = 1.f + 0.045f * PowertrainDsp.ImepLp + 0.025f * PowertrainDsp.RoughLp2;

    for (int32 I = 0; I < Count; ++I)
    {
        float OnL = 0.f, OnR = 0.f;
        if (OnSampleLo) SampleLoopCubic(*OnSampleLo, Gt3OnPos[OnLo], OnPitch0, OnL, OnR);
        if (OnHi != OnLo && OnSampleHi)
        {
            float L1 = 0.f, R1 = 0.f;
            SampleLoopCubic(*OnSampleHi, Gt3OnPos[OnHi], OnPitch1, L1, R1);
            OnL = OnL * OnWLo + L1 * OnWHi;
            OnR = OnR * OnWLo + R1 * OnWHi;
        }

        float OffL = 0.f, OffR = 0.f;
        if (bUseOff)
        {
            if (OffSampleLo) SampleLoopCubic(*OffSampleLo, Gt3OffPos[OffLo], OffPitch0, OffL, OffR);
            if (OffHi != OffLo && OffSampleHi)
            {
                float L1 = 0.f, R1 = 0.f;
                SampleLoopCubic(*OffSampleHi, Gt3OffPos[OffHi], OffPitch1, L1, R1);
                OffL = OffL * OffWLo + L1 * OffWHi;
                OffR = OffR * OffWLo + R1 * OffWHi;
            }
        }

        // Firing-frequency combustion cycle micro-roughness breathing (12 kHz control rate -> zero audible stepping, 4x faster).
        if ((I & 3) == 0)
        {
            const float NoiseSample = PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.RoughLp1 += RoughCoef * (NoiseSample - PowertrainDsp.RoughLp1);
            PowertrainDsp.RoughLp2 += RoughCoef * (PowertrainDsp.RoughLp1 - PowertrainDsp.RoughLp2);
            PowertrainDsp.ImepLp += ImepCoef * (PowertrainDsp.RoughLp2 - PowertrainDsp.ImepLp);
            Breath = 1.f + RoughDepth * (0.60f * PowertrainDsp.RoughLp2 + 0.40f * PowertrainDsp.ImepLp);
            MechBreath = 1.f + 0.045f * PowertrainDsp.ImepLp + 0.025f * PowertrainDsp.RoughLp2;
        }

        const float RawL = (OnL * OnWeight + OffL * OffWeight) * EngGain * Breath;
        const float RawR = (OnR * OnWeight + OffR * OffWeight) * EngGain * Breath;
        const float DL = RawL * SatDrive;
        const float DR = RawR * SatDrive;
        float EngL = FastTanh(DL + SatAsym * DL * DL) * SatNorm;
        float EngR = FastTanh(DR + SatAsym * DR * DR) * SatNorm;

        // Dynamic part-throttle / off-load throat filter (bypassed at WOT -> 0 cycles at full throttle).
        PowertrainDsp.ThroatLp.Process(EngL, EngR);

        // Stationary 4-band physical formant filter bank (3 peaking cavities + boost-coupled HF LP).
        PowertrainDsp.Formants[0].Process(EngL, EngR);
        PowertrainDsp.Formants[1].Process(EngL, EngR);
        PowertrainDsp.Formants[2].Process(EngL, EngR);
        PowertrainDsp.ExhaustLp.Process(EngL, EngR);

        // Wave 2: Dedicated throttle-coupled intake stem (opens instantaneously & non-linearly with Throttle,
        // weighted strongly in Hood perspective per front/mid/rear engine placement!).
        float StemInL = 0.f, StemInR = 0.f;
        if (bUseIntakeStem)
        {
            SampleLoopLinearStereo(*InSampleLo, Gt3IntakePos[InLo], InPitch0, StemInL, StemInR);
            if (InSampleHi)
            {
                float I1L = 0.f, I1R = 0.f;
                SampleLoopLinearStereo(*InSampleHi, Gt3IntakePos[InHi], InPitch1, I1L, I1R);
                StemInL = StemInL * InWLo + I1L * InWHi;
                StemInR = StemInR * InWLo + I1R * InWHi;
            }
            StemInL *= IntakeStemGain * Breath;
            StemInR *= IntakeStemGain * Breath;
        }

        // Engine-placement perspective matrix (Front/Mid/Rear cabin occlusion + cavity resonance + dedicated intake stem).
        float OutEngL = EngL + StemInL;
        float OutEngR = EngR + StemInR;
        if (bUseHood)
        {
            float CabL = EngL, CabR = EngR;
            PowertrainDsp.CabinLp.Process(CabL, CabR);
            OutEngL = FMath::Lerp(EngL, CabL, CabinBlend) * ExhaustRearScale + StemInL;
            OutEngR = FMath::Lerp(EngR, CabR, CabinBlend) * ExhaustRearScale + StemInR;

            float IntL = EngL, IntR = EngR;
            PowertrainDsp.IntakeBp.Process(IntL, IntR);
            OutEngL += IntL * IntakeMix;
            OutEngR += IntR * IntakeMix;

            PowertrainDsp.CabinRes.Process(OutEngL, OutEngR);
            OutEngL *= HoodOutScale;
            OutEngR *= HoodOutScale;
        }

        float GbL = 0.f, GbR = 0.f;
        if (bUseGearbox)
        {
            SampleLoopCubic(*GbSample, Gt3GearboxPos, GbStep, GbL, GbR);
            const float GbMod = GbGain * MechBreath;
            GbL *= GbMod;
            GbR *= GbMod;
        }

        float TbL = 0.f, TbR = 0.f;
        if (bUseTurbo)
        {
            SampleLoopLinearStereo(*TurboSample, Gt3TurboSpoolPos, TurboStep, TbL, TbR);
            const float TbMod = TurboGain * MechBreath;
            TbL *= TbMod;
            TbR *= TbMod;
            if (bUseTurboAir)
            {
                float AirL = PowertrainDsp.RoughRng.NextSigned();
                float AirR = 0.68f * AirL + 0.32f * PowertrainDsp.RoughRng.NextSigned();
                PowertrainDsp.TurboAirBp.Process(AirL, AirR);
                TbL += AirL * TurboAirOutGain;
                TbR += AirR * TurboAirOutGain;
            }
        }

        EgoBus.BufL[I] += OutEngL + GbL + TbL;
        EgoBus.BufR[I] += OutEngR + GbR + TbR;
    }
}

void FVoice::RenderEvPowertrainSubBlock(int32 Count)
{
    // Stationary 4-band SU7 Ultra EV housing formant bank (420 / 2100 / 4800 Hz + 12 kHz LP).
    if (!PowertrainDsp.bEvFiltersInit)
    {
        PowertrainDsp.EvFormants[0].Reset();
        PowertrainDsp.EvFormants[0].SetPeaking(Rate, 420.f,  1.85f, 2.2f);
        PowertrainDsp.EvFormants[1].Reset();
        PowertrainDsp.EvFormants[1].SetPeaking(Rate, 2100.f, 1.45f, 3.2f);
        PowertrainDsp.EvFormants[2].Reset();
        PowertrainDsp.EvFormants[2].SetPeaking(Rate, 4800.f, 1.35f, 3.2f);
        PowertrainDsp.EvHousingLp.Reset();
        PowertrainDsp.EvHousingLp.SetLowPass(Rate, 12000.f, 0.7071f);
        PowertrainDsp.EvCabinRes.Reset();
        PowertrainDsp.LastEvCabinResDb = -100.f;
        PowertrainDsp.bEvFiltersInit = true;
    }

    const float SubDt = Dt * float(Count);
    const float SubSlow = 1.f - FMath::Exp(-SubDt * 26.f);

    const float SpeedKph = FMath::Clamp(State.SpeedKph, 0.f, 380.f);
    const float SpeedNorm = Unit(SpeedKph / 350.f);
    const float MotorRpm = (State.MotorRpm > 10.f) ? State.MotorRpm : (SpeedNorm * 27200.f);
    const float MotorNorm = Unit(MotorRpm / 27200.f);
    const float DriveLoad = FMath::Clamp(
        (State.Wheel.bValid || State.MotorLoad > 0.001f)
            ? State.MotorLoad
            : (Unit(State.Throttle) * (0.35f + 0.65f * Unit(SpeedKph / 18.f))),
        0.f, 1.f);
    const float RegenLoad = FMath::Clamp(
        (State.Wheel.bValid || State.RegenLoad > 0.001f)
            ? State.RegenLoad
            : (Unit(-State.ForwardG * 0.85f) * Unit(SpeedKph / 20.f)),
        0.f, 1.f);
    LoadSmooth += SubSlow * (DriveLoad - LoadSmooth);
    Overrun += SubSlow * (RegenLoad - Overrun);
    const float RateScale = 48000.f / Rate;

    const double LowStep = double(FMath::Clamp(0.42f + 1.85f * FMath::Pow(MotorNorm, 0.75f), 0.40f, 2.35f)) * double(RateScale);
    const float LowPresence = FMath::Max(Unit(SpeedKph / 6.f), Unit(MotorRpm / 3500.f) * 0.75f)
        * (1.f - 0.55f * FMath::SmoothStep(0.45f, 0.95f, MotorNorm));
    const float LowGain = (0.045f + 0.36f * LowPresence) * (0.42f + 0.58f * FMath::Max(LoadSmooth, Overrun * 0.85f));

    const double HiStep = double(FMath::Clamp(0.40f + 1.95f * FMath::Pow(MotorNorm, 0.85f), 0.38f, 2.40f)) * double(RateScale);
    const float HiFade = FMath::SmoothStep(0.04f, 0.35f, MotorNorm);
    // Crossfade motor drive whine smoothly down during pure regenerative braking so it hands off
    // cleanly into the regen inverter layer instead of stacking both at full level under braking.
    const float HiGain = HiFade * (0.36f + 0.82f * MotorNorm) * (0.28f + 0.96f * LoadSmooth) * (1.f - 0.32f * Overrun);

    const double TqStep = double(FMath::Clamp(0.50f + 1.55f * MotorNorm, 0.48f, 2.10f)) * double(RateScale);
    const float TqGain = LoadSmooth * LoadSmooth * (0.18f + 0.58f * Unit(SpeedKph / 25.f));

    const double RgStep = double(FMath::Clamp(0.52f + 1.65f * MotorNorm * (1.f - 0.08f * Overrun), 0.45f, 2.20f)) * double(RateScale);
    const float RgGain = Overrun * Unit(SpeedKph / 12.f) * (0.50f + 0.32f * MotorNorm);

    // Torque-stepped 800V SiC inverter carrier with realistic Spread-Spectrum Frequency Modulation (SSFM)
    // and subtle tri-motor rotor beat diffusion so 14 s straights have zero pure-tone 5800 Hz ear fatigue (< 0.08 single-bin energy).
    const float SicCarrierHz = (MotorNorm < 0.30f) ? 3400.f : ((MotorNorm < 0.65f) ? 4600.f : 5800.f);
    const float SicSpreadHz = (MotorNorm >= 0.65f) ? 540.f : 220.f;
    const float SicHighSpdAtten = 1.f - 0.45f * FMath::SmoothStep(0.65f, 0.95f, MotorNorm);
    const float StatorGrowlHz = 380.f + 240.f * MotorNorm;
    const float StatorPhaseStep = 2.f * UE_PI * StatorGrowlHz * Dt;
    const float MovingEv = Unit(SpeedKph / 8.f);
    const float SicCarrierGain = MovingEv * (0.014f + 0.032f * FMath::Max(LoadSmooth, Overrun * 0.8f)) * SicHighSpdAtten;
    const float StatorGrowlGain = MovingEv * LoadSmooth * LoadSmooth * 0.030f;

    const float EvCtrlDt = Dt * 4.f;
    const float EvSicWanderCoef = 1.f - FMath::Exp(-2.f * UE_PI * 140.f * EvCtrlDt);
    const float EvDriftCoef = 1.f - FMath::Exp(-2.f * UE_PI * 45.f * EvCtrlDt);
    // Sub-bin-rate (~9.5 Hz) triangle SSFM sweep glides smoothly across consecutive FFT bins without
    // creating discrete periodic Bessel sidebands, eliminating narrowband 5800 Hz pure-tone ear fatigue
    // while keeping motor pitch drift imperceptibly subtle (+/-0.8% tri-motor rotor beat).
    const float EvSweepRate = 9.5f * EvCtrlDt;
    const float HighSpdBeatDepth = 0.008f * FMath::SmoothStep(0.55f, 0.90f, MotorNorm);
    float SicPhaseStep = 2.f * UE_PI * SicCarrierHz * Dt;
    float EvMotorBreath = 1.f;
    double LowStepMod = LowStep;
    double HiStepMod = HiStep;
    double TqStepMod = TqStep;

    const float HoodAmt = Unit(State.Hood);
    const float TargetEvCabDb = 3.8f * HoodAmt;
    if (FMath::Abs(TargetEvCabDb - PowertrainDsp.LastEvCabinResDb) > 0.12f)
    {
        PowertrainDsp.EvCabinRes.SetPeaking(Rate, 420.f, 1.4f, TargetEvCabDb);
        PowertrainDsp.LastEvCabinResDb = TargetEvCabDb;
    }

    const float CabinBoost = 1.f + 0.24f * HoodAmt;
    const float FarRoll = 1.f - 0.18f * Unit(State.Far);

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    // 0.584 matches exact RMS parity between the consolidated 4-tap ER and legacy 2-tap EV ER.
    EgoBus.ReverbSend = GetReflectWet() * FarRoll * 0.584f;

    for (int32 I = 0; I < Count; ++I)
    {
        if ((I & 3) == 0)
        {
            const float Nz1 = PowertrainDsp.RoughRng.NextSigned();
            const float Nz2 = PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.EvSicWanderLp += EvSicWanderCoef * (Nz1 - PowertrainDsp.EvSicWanderLp);
            PowertrainDsp.EvMotorDriftLp += EvDriftCoef * (Nz2 - PowertrainDsp.EvMotorDriftLp);
            PowertrainDsp.EvSicSweepPhase += EvSweepRate;
            if (PowertrainDsp.EvSicSweepPhase >= 1.f) PowertrainDsp.EvSicSweepPhase -= 1.f;
            // Uniform-PDF triangle glide in [-1, +1] combined with band-limited random dither.
            const float Tri = 4.f * FMath::Abs(PowertrainDsp.EvSicSweepPhase - 0.5f) - 1.f;
            const float SicModNorm = FMath::Clamp(0.65f * Tri + 0.35f * PowertrainDsp.EvSicWanderLp * 2.4f, -1.f, 1.f);
            const float InstantSicHz = SicCarrierHz + SicSpreadHz * SicModNorm;
            SicPhaseStep = 2.f * UE_PI * InstantSicHz * Dt;
            const float MotorModNorm = FMath::Clamp(0.70f * Tri + 0.30f * PowertrainDsp.EvMotorDriftLp * 2.4f, -1.f, 1.f);
            EvMotorBreath = 1.f + 0.045f * MotorModNorm;
            const double BeatScale = 1.0 + double(HighSpdBeatDepth * MotorModNorm);
            LowStepMod = LowStep * BeatScale;
            HiStepMod = HiStep * BeatScale;
            TqStepMod = TqStep * (1.0 - double(HighSpdBeatDepth * 0.90f * MotorModNorm));
        }

        float LowL = 0.f, LowR = 0.f;
        SampleLoopCubic(Bank->EvInverterLow, EvLowPos, LowStepMod, LowL, LowR);
        float HiL = 0.f, HiR = 0.f;
        SampleLoopCubic(Bank->EvMotorHigh, EvHighPos, HiStepMod, HiL, HiR);
        float TqL = 0.f, TqR = 0.f;
        SampleLoopCubic(Bank->EvTorqueSurge, EvTorquePos, TqStepMod, TqL, TqR);
        float RgL = 0.f, RgR = 0.f;
        SampleLoopCubic(Bank->EvRegenWhine, EvRegenPos, RgStep, RgL, RgR);

        // Load-coupled stator electromagnetic growl + spread-spectrum 800V SiC carrier shimmer (phase-coherent L/R).
        PowertrainDsp.EvStatorPhase += StatorPhaseStep;
        if (PowertrainDsp.EvStatorPhase > 2.f * UE_PI) PowertrainDsp.EvStatorPhase -= 2.f * UE_PI;
        PowertrainDsp.EvCarrierPhase += SicPhaseStep;
        if (PowertrainDsp.EvCarrierPhase > 2.f * UE_PI) PowertrainDsp.EvCarrierPhase -= 2.f * UE_PI;
        const float StatorSig = (FMath::Sin(PowertrainDsp.EvStatorPhase)
            + 0.45f * FMath::Sin(2.f * PowertrainDsp.EvStatorPhase + 0.35f)) * StatorGrowlGain;
        const float SicMod = 0.72f + 0.28f * FMath::Sin(PowertrainDsp.EvStatorPhase * 0.25f);
        const float SicL = FMath::Sin(PowertrainDsp.EvCarrierPhase) * SicMod * SicCarrierGain;
        const float SicR = FMath::Sin(PowertrainDsp.EvCarrierPhase + 0.28f) * SicMod * SicCarrierGain;

        const float HiMod = HiGain * EvMotorBreath;
        float L = (LowL * LowGain + HiL * HiMod + TqL * TqGain + RgL * RgGain + StatorSig + SicL) * CabinBoost;
        float R = (LowR * LowGain + HiR * HiMod + TqR * TqGain + RgR * RgGain + StatorSig + SicR) * CabinBoost;

        // Stationary 4-band EV housing formants (420 / 2100 / 4800 Hz + 12 kHz LP).
        PowertrainDsp.EvFormants[0].Process(L, R);
        PowertrainDsp.EvFormants[1].Process(L, R);
        PowertrainDsp.EvFormants[2].Process(L, R);
        PowertrainDsp.EvHousingLp.Process(L, R);
        if (HoodAmt > 0.001f)
            PowertrainDsp.EvCabinRes.Process(L, R);

        const float Mid = 0.5f * (L + R);
        const float Side = 0.5f * (L - R);
        EgoBus.BufL[I] += Mid + 0.42f * Side;
        EgoBus.BufR[I] += Mid - 0.42f * Side;
    }
}
}
