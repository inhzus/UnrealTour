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
}

void FVoice::RenderGt3PowertrainSubBlock(int32 Count)
{
    const FEngineAudioProfile& EngProf = GetEngineAudioProfile(State.Profile);
    const int32 OnCount = FMath::Clamp(EngProf.OnCount, 1, FEngineAudioProfile::MaxOnBands);
    const int32 OffCount = FMath::Clamp(EngProf.OffCount, 1, FEngineAudioProfile::MaxOffBands);
    const float SubDt = Dt * float(Count);
    const float SubFast = 1.f - FMath::Exp(-SubDt * 140.f);
    const float SubSlow = 1.f - FMath::Exp(-SubDt * 26.f);

    const float Rpm = FMath::Clamp(State.Rpm, EngProf.MinRpm, EngProf.MaxRpm);
    const float Rev = Unit((Rpm - EngProf.RevBaseRpm) / FMath::Max(EngProf.RevSpanRpm, 1.f));
    const float Thr = Unit(State.Throttle);
    const float TargetLoad = Unit(Thr * (0.88f + 0.20f * FMath::Max(State.ForwardG, 0.f)) + 0.78f * Blip);
    LoadSmooth += SubSlow * (TargetLoad - LoadSmooth);
    const float OverrunWant = Unit((Rev - 0.12f) * 1.9f) * Unit(1.f - 3.8f * Thr);
    Overrun += SubSlow * (OverrunWant - Overrun);
    const float RateScale = 48000.f / Rate;

    // Hard ignition-cut limiter (physics-driven on GT3, presentation fallback on legacy).
    const bool bLimWant = State.bPhysicsGearbox ? State.bPhysicsLimiter :
        (RawTach >= State.RedlineRpm - 120.f && RawThrottle > 0.55f);
    if (bLimWant)
    {
        LimiterPhase += SubDt * (EngProf.LimiterBaseHz + EngProf.LimiterRevHz * Rev);
        if (LimiterPhase >= 1.f) LimiterPhase -= FMath::FloorToFloat(LimiterPhase);
        const bool bCut = LimiterPhase < 0.50f;
        if (bCut != bLimiterCutting && PopCooldown <= 0.f)
        {
            TriggerEgoOneShot(EngProf.ExhaustPopGroup, 1.05f + 0.12f * Rng.NextSigned(), 0.65f, 0.62f);
            PopCooldown = 0.065f;
        }
        bLimiterCutting = bCut;
    }
    else
    {
        LimiterPhase = 0.f;
        bLimiterCutting = false;
    }
    LimiterCut += SubFast * ((bLimiterCutting ? 1.f : 0.f) - LimiterCut);

    // Physics-driven shift cut & auto-blip one-shot triggers.
    if (Cut > 0.48f) bCutEngaged = true;
    else if (bCutEngaged && Cut < 0.22f)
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
        if (Blip > 0.35f && !bBlipEngaged)
        {
            bBlipEngaged = true;
            TriggerEgoOneShot(EngProf.DownshiftBlipGroup, 0.92f + 0.14f * Rev, 0.78f, 0.80f);
        }
        else if (Blip < 0.12f)
        {
            bBlipEngaged = false;
        }
    }

    // Occasional overrun exhaust pops on high-RPM lift-off.
    PopCooldown = FMath::Max(0.f, PopCooldown - SubDt);
    if (Overrun > 0.22f && Thr < 0.18f && PopCooldown <= 0.f)
    {
        const float Prob = (0.65f + 2.2f * Overrun + 1.6f * Lift) * EngProf.ExhaustPopProbScale * SubDt;
        if (Rng.NextUnit() < Prob)
        {
            TriggerEgoOneShot(EngProf.ExhaustPopGroup, 0.86f + 0.28f * Rev + 0.08f * Rng.NextSigned(),
                0.42f + 0.28f * Overrun, 0.50f);
            PopCooldown = 0.11f + 0.14f * FMath::Abs(Rng.NextSigned());
        }
    }
    Lift *= FMath::Max(0.f, 1.f - 2.8f * SubDt);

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
    const double OnPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnLo], 1.f), 0.55f, 1.45f)) * double(RateScale);
    const double OnPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnHi], 1.f), 0.55f, 1.45f)) * double(RateScale);

    const bool bUseOff = (Overrun > 0.01f || LoadSmooth < 0.75f);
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
        OffPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffLo], 1.f), 0.55f, 1.45f)) * double(RateScale);
        OffPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffHi], 1.f), 0.55f, 1.45f)) * double(RateScale);
    }

    const FSample* OnSampleLo = Bank->GetSample(EngProf.OnSamples[OnLo]);
    const FSample* OnSampleHi = Bank->GetSample(EngProf.OnSamples[OnHi]);
    const FSample* OffSampleLo = bUseOff ? Bank->GetSample(EngProf.OffSamples[OffLo]) : nullptr;
    const FSample* OffSampleHi = bUseOff ? Bank->GetSample(EngProf.OffSamples[OffHi]) : nullptr;
    const FSample* GbSample = Bank->GetSample(EngProf.GearboxSample);

    const float OffMix = Unit(Overrun * 0.88f + (1.f - LoadSmooth) * 0.28f * Unit((Rpm - 1800.f) / 2000.f));
    const float OnWeight = FMath::Cos(OffMix * 0.5f * UE_PI);
    const float OffWeight = FMath::Sin(OffMix * 0.5f * UE_PI);

    const float IdleFloor = EngProf.IdleFloorBase + EngProf.IdleFloorRise * FMath::SmoothStep(EngProf.MinRpm, 1800.f, Rpm);
    const float RpmBuild = EngProf.RpmBuildBase + EngProf.RpmBuildScale * FMath::Pow(Rev, EngProf.RpmBuildExp);
    const float LoadBoost = EngProf.LoadBoostBase + EngProf.LoadBoostScale * LoadSmooth;
    const float CutMul = (1.f - 0.68f * Cut) * (1.f - 0.82f * LimiterCut);
    const float EngGain = (IdleFloor + RpmBuild * LoadBoost) * CutMul * EngProf.MasterEngineGain;

    const float SatDrive = 1.f + LoadSmooth * (EngProf.SatDriveBase + EngProf.SatDriveRev * Rev);
    const float SatAsym = EngProf.SatAsym * LoadSmooth * (0.40f + 0.60f * Rev);
    const float SatNorm = 1.f / (1.f + 0.36f * (SatDrive - 1.f));

    const bool bUseGearbox = (State.Gear > 0 && State.SpeedKph > 4.f && GbSample != nullptr);
    double GbStep = 0.0;
    float GbGain = 0.f;
    if (bUseGearbox)
    {
        const float SpeedNorm = Unit(State.SpeedKph / 280.f);
        const float GearRatioFactor = FMath::Clamp(EngProf.GearboxGearBase + EngProf.GearboxGearStep * float(State.Gear), 0.65f, 1.28f);
        const float GbPitch = FMath::Clamp((EngProf.GearboxPitchBase + EngProf.GearboxPitchSpeed * SpeedNorm) * GearRatioFactor, 0.35f, 2.55f);
        GbStep = double(GbPitch) * double(RateScale);
        const float GbLoad = 0.32f + 0.68f * FMath::Max(LoadSmooth, Overrun * 0.85f);
        GbGain = Unit(State.SpeedKph / 28.f) * (0.16f + 0.28f * SpeedNorm) * GbLoad
            * (1.f + EngProf.GearboxHoodBoost * State.Hood) * EngProf.GearboxGainScale;
    }

    // Twin-turbocharger boost pressure, continuous compressor spool & off-throttle wastegate/BOV flutter.
    // Skipped completely for NA profiles (Huracan V10, Porsche 992 Flat-6, Mercedes-AMG V8 -> 0 extra cycles).
    const FSample* TurboSample = nullptr;
    double TurboStep = 0.0;
    float TurboGain = 0.f;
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
            TurboStep = double(FMath::Clamp(TurboPitch, 0.55f, 1.95f)) * double(RateScale);
            TurboGain = FMath::SmoothStep(0.08f, 0.95f, TurboBoost)
                * (0.42f + 0.58f * LoadSmooth)
                * (1.f + EngProf.TurboHoodBoost * State.Hood)
                * EngProf.TurboSpoolGain;
        }
    }
    else
    {
        TurboBoost = 0.f;
        PrevTurboBoost = 0.f;
    }

    const float RearPersp = 1.f - 0.18f * State.Hood;
    const float IntakePresence = EngProf.IntakePresence * State.Hood;
    const float FarRoll = 1.f - 0.18f * Unit(State.Far);

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    // Consolidated AmbienceReverbBus wet send: matches bone-dry Hood (0.0), minimal Close (0.08),
    // and ambient Far (0.56 * FarRoll).
    EgoBus.ReverbSend = GetReflectWet() * FarRoll;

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

        const float RawL = (OnL * OnWeight + OffL * OffWeight) * EngGain;
        const float RawR = (OnR * OnWeight + OffR * OffWeight) * EngGain;
        const float DL = RawL * SatDrive;
        const float DR = RawR * SatDrive;
        const float EngL = FMath::Tanh(DL + SatAsym * DL * DL) * SatNorm;
        const float EngR = FMath::Tanh(DR + SatAsym * DR * DR) * SatNorm;

        float GbL = 0.f, GbR = 0.f;
        if (bUseGearbox)
        {
            SampleLoopCubic(*GbSample, Gt3GearboxPos, GbStep, GbL, GbR);
            GbL *= GbGain;
            GbR *= GbGain;
        }

        float TbL = 0.f, TbR = 0.f;
        if (TurboSample && TurboGain > 0.001f)
        {
            SampleLoopCubic(*TurboSample, Gt3TurboSpoolPos, TurboStep, TbL, TbR);
            TbL *= TurboGain;
            TbR *= TurboGain;
        }

        HoodLpL += HoodLpCoef * (EngL - HoodLpL);
        HoodLpR += HoodLpCoef * (EngR - HoodLpR);
        const float IntakeHiL = EngL - HoodLpL;
        const float IntakeHiR = EngR - HoodLpR;

        EgoBus.BufL[I] += EngL * RearPersp + IntakeHiL * IntakePresence + GbL + TbL;
        EgoBus.BufR[I] += EngR * RearPersp + IntakeHiR * IntakePresence + GbR + TbR;
    }
}

void FVoice::RenderEvPowertrainSubBlock(int32 Count)
{
    const float SubDt = Dt * float(Count);
    const float SubSlow = 1.f - FMath::Exp(-SubDt * 26.f);

    const float SpeedKph = FMath::Clamp(State.SpeedKph, 0.f, 360.f);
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
    const float LowGain = (0.07f + 0.56f * LowPresence) * (0.42f + 0.58f * FMath::Max(LoadSmooth, Overrun * 0.85f));

    const double HiStep = double(FMath::Clamp(0.40f + 1.95f * FMath::Pow(MotorNorm, 0.85f), 0.38f, 2.40f)) * double(RateScale);
    const float HiFade = FMath::SmoothStep(0.04f, 0.35f, MotorNorm);
    // Crossfade motor drive whine smoothly down during pure regenerative braking so it hands off
    // cleanly into the regen inverter layer instead of stacking both at full level under braking.
    const float HiGain = HiFade * (0.52f + 1.26f * MotorNorm) * (0.28f + 0.98f * LoadSmooth) * (1.f - 0.32f * Overrun);

    const double TqStep = double(FMath::Clamp(0.50f + 1.55f * MotorNorm, 0.48f, 2.10f)) * double(RateScale);
    const float TqGain = LoadSmooth * LoadSmooth * (0.26f + 0.88f * Unit(SpeedKph / 25.f));

    const double RgStep = double(FMath::Clamp(0.52f + 1.65f * MotorNorm * (1.f - 0.08f * Overrun), 0.45f, 2.20f)) * double(RateScale);
    const float RgGain = Overrun * Unit(SpeedKph / 12.f) * (0.68f + 0.42f * MotorNorm);

    const float CabinBoost = 1.f + 0.26f * State.Hood;
    const float FarRoll = 1.f - 0.18f * Unit(State.Far);

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    // 0.584 matches exact RMS parity between the consolidated 4-tap ER and legacy 2-tap EV ER.
    EgoBus.ReverbSend = GetReflectWet() * FarRoll * 0.584f;

    for (int32 I = 0; I < Count; ++I)
    {
        float LowL = 0.f, LowR = 0.f;
        SampleLoopCubic(Bank->EvInverterLow, EvLowPos, LowStep, LowL, LowR);
        float HiL = 0.f, HiR = 0.f;
        SampleLoopCubic(Bank->EvMotorHigh, EvHighPos, HiStep, HiL, HiR);
        float TqL = 0.f, TqR = 0.f;
        SampleLoopCubic(Bank->EvTorqueSurge, EvTorquePos, TqStep, TqL, TqR);
        float RgL = 0.f, RgR = 0.f;
        SampleLoopCubic(Bank->EvRegenWhine, EvRegenPos, RgStep, RgL, RgR);

        float L = (LowL * LowGain + HiL * HiGain + TqL * TqGain + RgL * RgGain) * CabinBoost;
        float R = (LowR * LowGain + HiR * HiGain + TqR * TqGain + RgR * RgGain) * CabinBoost;

        const float Mid = 0.5f * (L + R);
        const float Side = 0.5f * (L - R);
        EgoBus.BufL[I] += Mid + 0.42f * Side;
        EgoBus.BufR[I] += Mid - 0.42f * Side;
    }
}
}
