#include "TourSound.h"
#include "TourAudioChassisProfile.h"
#include "TourAudioPowertrainProfile.h"

namespace TourSound
{
using namespace TourAudio;

static FORCEINLINE void ReadLoopStereoFast(const float* RESTRICT L, const float* RESTRICT R, int32 N, double dN,
    double& Cursor, double Step, float& OutL, float& OutR)
{
    Cursor += Step;
    if (Cursor >= dN)
    {
        Cursor -= dN;
        if (Cursor >= dN) Cursor = FMath::Fmod(Cursor, dN);
    }
    const int32 I0 = int32(Cursor);
    const int32 I1 = (I0 + 1 >= N) ? 0 : (I0 + 1);
    const float T = float(Cursor - double(I0));
    OutL = L[I0] + T * (L[I1] - L[I0]);
    OutR = R[I0] + T * (R[I1] - R[I0]);
}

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
    namespace PA = PowertrainAcoustics;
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
        const float ProxEnv = (MaxWallDistM > WallSlapbackMaxDistM + 0.01f)
            ? FMath::Pow(Prox, PA::WallSlapExtendedExp)
            : (Prox * Prox);
        TargetSlapGain = ProxEnv * PA::WallSlapProxGain * ReflScale * FMath::Lerp(1.f, PA::WallSlapHoodScale, HoodAmt);
    }

    const float SubDt = Dt * float(Count);
    const float SlapCoef = 1.f - FMath::Exp(-SubDt * PA::WallSlapSmoothRateHz);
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
        if (bNearWall)
        {
            const float TargetDelayMs = FMath::Clamp((2.f * SafeWallDistM / PA::SpeedOfSoundMps) * 1000.f,
                WallSlapbackMinDelayMs, WallSlapbackExtendedMaxDelayMs);
            const float TargetDelaySamples = FMath::Clamp(TargetDelayMs * 0.001f * Rate, PA::WallSlapMinSamples, float(FWallSlapbackDelay::BufSize - 8));
            if (!PowertrainDsp.WallSlapback.bDirty)
            {
                PowertrainDsp.WallSlapDelaySamples = TargetDelaySamples;
            }
            else
            {
                const bool bSuddenOutwardExit = (TargetDelaySamples > PowertrainDsp.WallSlapDelaySamples + PA::WallSlapJumpSamples)
                    && (TargetSlapGain < PowertrainDsp.WallSlapGain * 0.5f);
                if (!bSuddenOutwardExit)
                {
                    PowertrainDsp.WallSlapDelaySamples += SlapCoef * (TargetDelaySamples - PowertrainDsp.WallSlapDelaySamples);
                }
            }
        }

        const float SafePan = FMath::Clamp(FMath::IsFinite(State.WallPan) ? State.WallPan : 0.f, -1.f, 1.f);
        const float Theta = (SafePan * PA::WallSlapPanSpread + 1.f) * 0.25f * UE_PI;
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
    namespace PA = PowertrainAcoustics;
    const FEngineAudioProfile& EngProf = GetEngineAudioProfile(State.Profile);
    const int32 OnCount = FMath::Clamp(EngProf.OnCount, 1, FEngineAudioProfile::MaxOnBands);
    const int32 OffCount = FMath::Clamp(EngProf.OffCount, 1, FEngineAudioProfile::MaxOffBands);
    const float SubDt = Dt * float(Count);
    const float SubFast = 1.f - FMath::Exp(-SubDt * PA::SubFastRateHz);

    // Precompute stationary gentle physical cavity formant bank (<= +/-7 dB) & perspective filter coefficients ONLY on profile change.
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

        PowertrainDsp.OverrunHollowBp.Reset();
        PowertrainDsp.OverrunHollowBp.SetBandPass(Rate,
            EngProf.OverrunHollowHz * 0.65f, EngProf.OverrunHollowHz * 1.65f);

        // Audio 1.3 Pillar 1: Per-layout throttle-snap induction burst filter & thermal overrun crackle resonator.
        const PA::FThrottleSnapSpec SnapSpec = PA::GetThrottleSnapSpec(State.Profile);
        PowertrainDsp.ThrottleSnapBp.Reset();
        PowertrainDsp.ThrottleSnapBp.SetBandPass(Rate, SnapSpec.BandLoHz, SnapSpec.BandHiHz);

        const PA::FThermalCrackleSpec CrackSpec = PA::GetThermalCrackleSpec(State.Profile);
        PowertrainDsp.ThermalCrackleBpL.Reset();
        PowertrainDsp.ThermalCrackleBpR.Reset();
        PowertrainDsp.ThermalCrackleBpL.Tune(Rate, CrackSpec.CenterHz, CrackSpec.Q);
        PowertrainDsp.ThermalCrackleBpR.Tune(Rate, CrackSpec.CenterHz * 1.045f, CrackSpec.Q);

        PowertrainDsp.LastExhaustLpHz = -1.f;
        PowertrainDsp.LastThroatHz = -1.f;
        PowertrainDsp.LastCabinResDb = -100.f;
        PowertrainDsp.LastMonocoqueHz = 0.f;
        PowertrainDsp.LastProfile = State.Profile;
    }

    // Audio 1.2 Pillar 2 + Audio 1.3 Pillar 1: Clutch chatter & Physics 1.4 chassis-stiffness-coupled monocoque mode.
    const float TargetMonoHz = PA::GetChassisMonocoqueBaseHz(State.Profile, State.ChassisStiffnessNorm);
    if (!PowertrainDsp.bDrivelineFiltersInit)
    {
        namespace DA = DrivelineAcoustics;
        PowertrainDsp.ClutchChatterBp0.Tune(Rate, DA::ClutchBp0Hz, DA::ClutchBp0Q);
        PowertrainDsp.ClutchChatterBp1.Tune(Rate, DA::ClutchBp1Hz, DA::ClutchBp1Q);
        PowertrainDsp.MonocoqueSubBpL.Tune(Rate, TargetMonoHz, DA::MonocoqueQ);
        PowertrainDsp.MonocoqueSubBpR.Tune(Rate, TargetMonoHz * PA::MonocoqueStereoDetuneRatio, DA::MonocoqueQ);
        PowertrainDsp.LastMonocoqueHz = TargetMonoHz;
        PowertrainDsp.bDrivelineFiltersInit = true;
    }
    else if (FMath::Abs(TargetMonoHz - PowertrainDsp.LastMonocoqueHz) > PA::MonocoqueRetuneDeltaHz)
    {
        namespace DA = DrivelineAcoustics;
        PowertrainDsp.MonocoqueSubBpL.Tune(Rate, TargetMonoHz, DA::MonocoqueQ);
        PowertrainDsp.MonocoqueSubBpR.Tune(Rate, TargetMonoHz * PA::MonocoqueStereoDetuneRatio, DA::MonocoqueQ);
        PowertrainDsp.LastMonocoqueHz = TargetMonoHz;
    }

    const float Rpm = FMath::Clamp(State.Rpm, EngProf.MinRpm, EngProf.MaxRpm);
    const float Rev = Unit((Rpm - EngProf.RevBaseRpm) / FMath::Max(EngProf.RevSpanRpm, 1.f));
    const float Thr = Unit(State.Throttle);
    const float RateScale = PA::ReferenceSampleRateHz / Rate;

    // Wave 1 fast EngineThrottleActual (tau = 6 ms) + Audio 1.3 throttle-snap induction burst detector.
    const float RawThrActual = (State.EngineThrottleActual >= 0.f && FMath::IsFinite(State.EngineThrottleActual))
        ? Unit(State.EngineThrottleActual)
        : Unit(FMath::Max(RawThrottle, 0.78f * Blip));
    const float SubThr6ms = 1.f - FMath::Exp(-SubDt / PA::FastThrottleTauSec);
    PowertrainDsp.PrevFastThrottle = FastThrottle;
    FastThrottle += SubThr6ms * (RawThrActual - FastThrottle);

    const PA::FThrottleSnapSpec SnapSpec = PA::GetThrottleSnapSpec(State.Profile);
    const float FastThrottleRate = FMath::Max(0.f, (FastThrottle - PowertrainDsp.PrevFastThrottle) / FMath::Max(SubDt, 1e-4f));
    PowertrainDsp.ThrottleSnapCooldown = FMath::Max(0.f, PowertrainDsp.ThrottleSnapCooldown - SubDt);
    if (FastThrottleRate > PA::ThrottleSnapRateThresh && PowertrainDsp.ThrottleSnapCooldown <= 0.f)
    {
        const float SnapNorm = Unit((FastThrottleRate - PA::ThrottleSnapRateThresh) / (PA::ThrottleSnapRateFull - PA::ThrottleSnapRateThresh));
        const float SnapAmp = (0.35f + 0.65f * SnapNorm) * (0.45f + 0.55f * Rev);
        PowertrainDsp.ThrottleSnapEnv = FMath::Max(PowertrainDsp.ThrottleSnapEnv, SnapAmp);
        PowertrainDsp.ThrottleSnapCooldown = PA::ThrottleSnapCooldownSec;
    }
    PowertrainDsp.ThrottleSnapEnv *= FMath::Exp(-SubDt / FMath::Max(SnapSpec.DecaySec, 0.010f));
    if (PowertrainDsp.ThrottleSnapEnv < 0.001f) PowertrainDsp.ThrottleSnapEnv = 0.f;

    const float TargetLoad = (State.EngineTorqueNorm >= 0.f && FMath::IsFinite(State.EngineTorqueNorm))
        ? Unit(State.EngineTorqueNorm)
        : Unit(Thr * (0.88f + 0.20f * FMath::Max(State.ForwardG, 0.f)) + 0.78f * Blip);
    const float LoadTau = (TargetLoad >= LoadSmooth) ? PA::LoadAttackTauSec : PA::LoadReleaseTauSec;
    LoadSmooth += (1.f - FMath::Exp(-SubDt / LoadTau)) * (TargetLoad - LoadSmooth);

    // 3-Zone Signed-Torque Overrun State Machine (Positive Drive / Zero Coast / Negative Engine-Braking Overrun).
    const float LegacyOverrunWant = Unit((Rev - 0.12f) * 1.9f) * Unit(1.f - 3.8f * Thr);
    const float TargetClutch = bHasWave0Telemetry
        ? Unit(State.ClutchEngagement)
        : ((State.Gear <= 0) ? 0.f : ((Blip > 0.25f) ? 0.12f : 1.f));
    ClutchSmooth += SubThr6ms * (TargetClutch - ClutchSmooth);

    const float TargetSignedDrv = bHasWave0Telemetry
        ? FMath::Clamp(State.SignedDrivelineTorqueNorm, -1.f, 1.f)
        : ((State.Gear <= 0 || Cut > 0.35f || Blip > 0.25f)
            ? 0.f
            : FMath::Clamp(TargetLoad - LegacyOverrunWant * 0.85f, -1.f, 1.f));
    const float SignedDrvTau = (FMath::Abs(TargetSignedDrv) >= FMath::Abs(SignedDrvSmooth))
        ? PA::SignedDrvAttackTauSec : PA::SignedDrvReleaseTauSec;
    SignedDrvSmooth += (1.f - FMath::Exp(-SubDt / SignedDrvTau)) * (TargetSignedDrv - SignedDrvSmooth);

    RpmRateSmooth += (1.f - FMath::Exp(-SubDt / PA::RpmRateSmoothTauSec)) * (State.RpmRatePerSec - RpmRateSmooth);

    const float DriveZone = Unit((SignedDrvSmooth - 0.05f) / 0.20f) * Unit((ClutchSmooth - 0.20f) / 0.30f);
    const float OverrunTarget = bHasWave0Telemetry
        ? (Unit((-SignedDrvSmooth - 0.05f) / 0.55f) * Unit((ClutchSmooth - 0.40f) / 0.30f) * Unit((Rpm - EngProf.RevBaseRpm) / 1400.f))
        : LegacyOverrunWant;
    const float OverrunTau = (OverrunTarget >= Overrun) ? EngProf.OverrunEvacTauSec : PA::OverrunReleaseTauSec;
    Overrun += (1.f - FMath::Exp(-SubDt / FMath::Max(OverrunTau, 0.006f))) * (OverrunTarget - Overrun);
    const float CoastZone = Unit((1.f - DriveZone) * (1.f - Overrun));

    // Audio 1.3 Pillar 1: ExhaustHeat smooth tracker (negative sentinel preserves legacy behavior when absent).
    if (State.ExhaustHeat >= 0.f && FMath::IsFinite(State.ExhaustHeat))
    {
        const float TargetHeat = Unit(State.ExhaustHeat);
        if (PowertrainDsp.ExhaustHeatSmooth < 0.f)
            PowertrainDsp.ExhaustHeatSmooth = TargetHeat;
        else
            PowertrainDsp.ExhaustHeatSmooth += (1.f - FMath::Exp(-SubDt / PA::ExhaustHeatSmoothTauSec)) * (TargetHeat - PowertrainDsp.ExhaustHeatSmooth);
    }
    else
    {
        PowertrainDsp.ExhaustHeatSmooth = -1.f;
    }

    // Audio 1.2 Pillar 2: Torque-proportional driveline lash clunk on signed-torque zero-crossing!
    // Scales impact gain smoothly with prior peak torque magnitude + gear-ratio leverage so 2nd-gear WOT
    // abrupt lift slams >= +6 dB harder than 6th-gear light cruise lift.
    LashDebounceS = FMath::Max(0.f, LashDebounceS - SubDt);
    if (State.Gear > 0 && ClutchSmooth > 0.55f)
    {
        namespace DA = DrivelineAcoustics;
        const float AbsDrv = FMath::Abs(SignedDrvSmooth);
        PowertrainDsp.PrevSignedDrvPeak = FMath::Max(
            PowertrainDsp.PrevSignedDrvPeak * FMath::Exp(-SubDt / 0.35f), AbsDrv);
        const int32 LashGearIdx = FMath::Clamp(State.Gear - 1, 0, 5);
        const float GearLev = DA::LashGearScale[LashGearIdx];
        auto ComputeLashGain = [&](float NewMag) -> float
        {
            const float StepMag = FMath::Clamp(
                (PowertrainDsp.PrevSignedDrvPeak + NewMag) / FMath::Max(DA::LashTorqueStepRef, 0.1f), 0.f, 1.35f);
            const float Scaled = FMath::Lerp(DA::LashMinGain, DA::LashMaxGain, FMath::SmoothStep(0.18f, 1.15f, StepMag * GearLev));
            return FMath::Clamp(Scaled, DA::LashMinGain, DA::LashMaxGain);
        };

        if (SignedDrvSmooth >= 0.12f)
        {
            if (DrivelineTorqueSign == int8(-1) && LashDebounceS <= 0.f)
            {
                const float Gain = ComputeLashGain(AbsDrv);
                TriggerMechTransient(2u, Gain);
                PowertrainDsp.MonocoqueExciteEnv = FMath::Max(PowertrainDsp.MonocoqueExciteEnv, Gain * 0.9f);
                ++DrivelineLashTriggers;
                LashDebounceS = DA::LashDebounceSec;
                PowertrainDsp.PrevSignedDrvPeak = AbsDrv;
            }
            DrivelineTorqueSign = int8(1);
        }
        else if (SignedDrvSmooth <= -0.08f)
        {
            if (DrivelineTorqueSign == int8(1) && LashDebounceS <= 0.f)
            {
                const float Gain = ComputeLashGain(AbsDrv);
                TriggerMechTransient(2u, Gain);
                PowertrainDsp.MonocoqueExciteEnv = FMath::Max(PowertrainDsp.MonocoqueExciteEnv, Gain * 0.95f);
                ++DrivelineLashTriggers;
                LashDebounceS = DA::LashDebounceSec;
                PowertrainDsp.PrevSignedDrvPeak = AbsDrv;
            }
            DrivelineTorqueSign = int8(-1);
        }
    }
    else if (State.Gear <= 0 || ClutchSmooth < 0.20f)
    {
        DrivelineTorqueSign = int8(0);
        PowertrainDsp.PrevSignedDrvPeak = 0.f;
    }

    // Audio 1.2 Pillar 2: Multi-plate sintered carbon clutch half-engagement micro-chatter
    // (active exclusively during launch/slip window ClutchEngagement in [0.05, 0.82] -> 0 cycles when locked!).
    {
        namespace DA = DrivelineAcoustics;
        float TargetClutchChatter = 0.f;
        if (State.Gear > 0 && ClutchSmooth > DA::ClutchChatterLo && ClutchSmooth < DA::ClutchChatterHi)
        {
            const float BandIn  = FMath::SmoothStep(DA::ClutchChatterLo, 0.22f, ClutchSmooth);
            const float BandOut = 1.f - FMath::SmoothStep(0.62f, DA::ClutchChatterHi, ClutchSmooth);
            const float RpmLoad = FMath::SmoothStep(1400.f, 4500.f, Rpm) * (0.35f + 0.65f * FMath::Max(LoadSmooth, Thr));
            TargetClutchChatter = BandIn * BandOut * RpmLoad;
        }
        const float ChatterRate = (TargetClutchChatter > PowertrainDsp.ClutchChatterEnv) ? 38.f : 24.f;
        PowertrainDsp.ClutchChatterEnv += (1.f - FMath::Exp(-SubDt * ChatterRate)) * (TargetClutchChatter - PowertrainDsp.ClutchChatterEnv);
        if (PowertrainDsp.ClutchChatterEnv < 0.0005f && TargetClutchChatter <= 0.f)
            PowertrainDsp.ClutchChatterEnv = 0.f;
    }

    // Distinct per-car ECU rev-limiter (single ignition-recovery edge + mild relief after > 0.4 s sustained limiter).
    const bool bLimWant = State.bPhysicsGearbox ? State.bPhysicsLimiter :
        (RawTach >= State.RedlineRpm - 120.f && RawThrottle > 0.55f);
    if (bLimWant)
    {
        LimiterHoldSec = FMath::Min(LimiterHoldSec + SubDt, 10.f);
        const float SustainedT = Unit((LimiterHoldSec - 0.40f) / 0.80f);
        const float LimPopGain = FMath::Lerp(0.56f, 0.42f, SustainedT);
        const float LimPopCooldown = EngProf.LimiterPopCooldownSec * FMath::Lerp(1.0f, 2.25f, SustainedT);

        LimiterPhase += SubDt * (EngProf.LimiterBaseHz + EngProf.LimiterRevHz * Rev);
        if (LimiterPhase >= 1.f) LimiterPhase -= FMath::FloorToFloat(LimiterPhase);
        const bool bCut = LimiterPhase < EngProf.LimiterDutyCycle;
        // Fire exclusively on ignition-recovery edge (!bCut && bLimiterCutting) to avoid 2x buzz & limiter pumping.
        // When Wave 0 Option A BackfireEventId is active, external limiter pops come 1:1 from BackfireEventId.
        if (!bCut && bLimiterCutting && PopCooldown <= 0.f && !bHasWave0Telemetry)
        {
            const bool bVoiceCapOk = (LimiterHoldSec <= 0.35f)
                || (OneShotPool.GetActiveCountForBus(EAudioBus::EgoPowertrain) < 3);
            if (bVoiceCapOk && Rng.NextUnit() < EngProf.LimiterPopRate)
            {
                TriggerEgoOneShot(EngProf.ExhaustPopGroup, 1.04f + 0.12f * Rng.NextSigned(), LimPopGain, 0.62f, true);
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

    // 4-Stage Pneumatic Sequential Shift State Machine (Channel M mechanical + Channel E pre-filter exhaust).
    // Supports BOTH Wave 0 exact ShiftPhase (UpshiftCut -> UpshiftEngage @ 36 ms, DownshiftBlip -> DownshiftSync)
    // AND downward-compatible legacy PhysicsShiftCut/PhysicsBlip edge detection!
    const EShiftPhase CurPhase = static_cast<EShiftPhase>(State.ShiftPhase);
    const EShiftPhase OldPhase = static_cast<EShiftPhase>(PrevShiftPhase);
    const float EdgeCut = State.bPhysicsGearbox ? RawCut : Cut;
    bool bTriggeredUpRelight = false;
    bool bTriggeredDownBlip = false;

    const bool bEnterUpshiftCut = (CurPhase == EShiftPhase::UpshiftCut && OldPhase != EShiftPhase::UpshiftCut)
        || (CurPhase == EShiftPhase::None && OldPhase == EShiftPhase::None && EdgeCut > 0.48f && !bCutEngaged);
    if (bEnterUpshiftCut)
    {
        bCutEngaged = true;
        TriggerMechTransient(0u, 0.34f); // Channel M: 4-8 ms pneumatic actuator disengage click
    }

    const bool bUpshiftRelightEdge = (OldPhase == EShiftPhase::UpshiftCut &&
            (CurPhase == EShiftPhase::UpshiftEngage || CurPhase == EShiftPhase::None))
        || (CurPhase == EShiftPhase::None && OldPhase == EShiftPhase::None && bCutEngaged && EdgeCut < 0.22f);
    if (bUpshiftRelightEdge)
    {
        bCutEngaged = false;
        bTriggeredUpRelight = true;
        TriggerMechTransient(1u, 0.48f); // Channel M: 8-14 ms pitchless dog-ring lock slam
        if (State.bPhysicsGearbox)
        {
            // Channel E: pre-filter exhaust relight bark (routed BEFORE Formants -> ExhaustLp -> CabinLp -> FIR -> Slapback!)
            TriggerEgoOneShot(EngProf.UpshiftBarkGroup, 0.96f + 0.12f * Rev, 0.68f, 0.82f, true);
            ++EgoUpshiftRelightTriggers;
        }
        else if (Thr > 0.25f)
        {
            TriggerEgoOneShot(EngProf.ExhaustPopGroup, 0.98f + 0.10f * Rng.NextSigned(), 0.54f, 0.55f, true);
        }

        // Post-shift torque bite (+1.6 dB ~45 ms) + 14-18 Hz damped rigid-driveshaft rebound.
        PowertrainDsp.TorqueBiteEnv = 1.0f;
        PowertrainDsp.MonocoqueExciteEnv = FMath::Max(PowertrainDsp.MonocoqueExciteEnv, 0.95f);
        const float RpmGap = (State.ShaftRpm > 500.f) ? FMath::Abs(Rpm - State.ShaftRpm) : 900.f;
        PowertrainDsp.ReboundEnv = FMath::Clamp(RpmGap / 1400.f, 0.40f, 1.0f);
        PowertrainDsp.ReboundPhase = 0.f;

        if (EngProf.bTurbocharged && TurboBoost > 0.42f && TurboFlutterCooldown <= 0.f)
        {
            TriggerEgoOneShot(EngProf.WastegateFlutterGroup, 0.96f + 0.14f * TurboBoost,
                EngProf.TurboFlutterShiftGain * TurboBoost, 0.62f, false);
            TurboFlutterCooldown = 0.26f;
        }
    }

    if (State.bPhysicsGearbox)
    {
        const bool bEnterDownBlip = (CurPhase == EShiftPhase::DownshiftBlip && OldPhase != EShiftPhase::DownshiftBlip)
            || (CurPhase == EShiftPhase::None && OldPhase == EShiftPhase::None && RawBlip > 0.35f && !bBlipEngaged);
        if (bEnterDownBlip)
        {
            bBlipEngaged = true;
            bTriggeredDownBlip = true;
            TriggerMechTransient(0u, 0.32f); // Channel M: pneumatic actuator + clutch-open click
            // Channel E: restrained downshift crack (0.46x) so live engine + fast 6 ms intake dominate the blip!
            TriggerEgoOneShot(EngProf.DownshiftBlipGroup, 0.94f + 0.12f * Rev, 0.46f, 0.80f, true);
            ++EgoDownshiftBlipTriggers;
        }
        else if (CurPhase != EShiftPhase::DownshiftBlip && RawBlip < 0.12f)
        {
            bBlipEngaged = false;
        }

        if (CurPhase == EShiftPhase::DownshiftSync && OldPhase != EShiftPhase::DownshiftSync)
        {
            TriggerMechTransient(1u, 0.44f); // Channel M: dog-ring sync lock into engine braking
            PowertrainDsp.ReboundEnv = FMath::Max(PowertrainDsp.ReboundEnv, 0.55f);
            PowertrainDsp.ReboundPhase = 0.f;
        }
    }

    // Monotonic ShiftEventCounter catch-up guarantees zero dropped shifts even at 30 fps frame stepping.
    if (State.ShiftEventCounter > LastShiftEventCounter)
    {
        if (!bTriggeredUpRelight && !bTriggeredDownBlip && OldPhase == EShiftPhase::None && CurPhase == EShiftPhase::None)
        {
            TriggerMechTransient(1u, 0.44f);
            TriggerEgoOneShot(EngProf.UpshiftBarkGroup, 0.96f + 0.12f * Rev, 0.62f, 0.80f, true);
            ++EgoUpshiftRelightTriggers;
            PowertrainDsp.TorqueBiteEnv = FMath::Max(PowertrainDsp.TorqueBiteEnv, 0.85f);
            PowertrainDsp.ReboundEnv = FMath::Max(PowertrainDsp.ReboundEnv, 0.50f);
            PowertrainDsp.ReboundPhase = 0.f;
        }
        LastShiftEventCounter = State.ShiftEventCounter;
    }
    PrevShiftPhase = State.ShiftPhase;

    // Audio 1.3 Pillar 1: Replace hardcoded pseudo-sine Rebound with live Physics 1.4 Zener elastic driveline ODE
    // velocity when |DrivelineTwistVelRadS| > 0.05 rad/s (retains smooth legacy fallback when tests leave it 0).
    PowertrainDsp.TorqueBiteEnv *= FMath::Exp(-SubDt / PA::TorqueBiteDecayTauSec);
    PowertrainDsp.ReboundEnv *= FMath::Exp(-SubDt / PA::ReboundFallbackDecayTauSec);
    const float RawTwistVel = FMath::IsFinite(State.DrivelineTwistVelRadS) ? State.DrivelineTwistVelRadS : 0.f;
    const float TwistSmoothCoef = 1.f - FMath::Exp(-SubDt / PA::TwistVelSmoothTauSec);
    PowertrainDsp.TwistVelSmooth += TwistSmoothCoef * (RawTwistVel - PowertrainDsp.TwistVelSmooth);
    const float AbsTwistVel = FMath::Abs(PowertrainDsp.TwistVelSmooth);
    float ReboundWave = 0.f;
    if (AbsTwistVel > PA::TwistVelActiveThresholdRadS)
    {
        const float TwistNorm = FMath::Clamp(PowertrainDsp.TwistVelSmooth / PA::TwistVelFullScaleRadS, -1.f, 1.f);
        ReboundWave = TwistNorm;
        PowertrainDsp.ReboundEnv = FMath::Max(PowertrainDsp.ReboundEnv, FMath::Abs(TwistNorm));
        PowertrainDsp.MonocoqueExciteEnv = FMath::Max(PowertrainDsp.MonocoqueExciteEnv, FMath::Abs(TwistNorm) * PA::TwistMonoPulseGain);
    }
    else if (PowertrainDsp.ReboundEnv > 1e-4f)
    {
        PowertrainDsp.ReboundPhase += SubDt * EngProf.ReboundHz;
        if (PowertrainDsp.ReboundPhase >= 1.f) PowertrainDsp.ReboundPhase -= FMath::FloorToFloat(PowertrainDsp.ReboundPhase);
        ReboundWave = FMath::Sin(2.f * UE_PI * PowertrainDsp.ReboundPhase) * PowertrainDsp.ReboundEnv;
    }
    const float ReboundGainMul = 1.f + PA::ReboundMaxGainMod * ReboundWave;
    const double ReboundPitchMul = 1.0 + double(PA::ReboundMaxPitchMod) * double(ReboundWave);
    const float TorqueBiteMul = 1.f + PA::TorqueBiteMaxBoost * PowertrainDsp.TorqueBiteEnv;

    // Bosch MS6.4 discrete TC1/TC2 ignition-cut stutter (18-22 ms period, -7 to -11 dB cylinder cut + recovery pulse).
    const bool bTcInputActive = (State.bTcIgnitionCutPulse != 0u) || (State.TcDriveCut > 0.05f);
    if (State.bTcIgnitionCutPulse != 0u)
    {
        PowertrainDsp.TcPulseHoldS = EngProf.TcCutPeriodSec * 1.15f;
    }
    else
    {
        PowertrainDsp.TcPulseHoldS = FMath::Max(0.f, PowertrainDsp.TcPulseHoldS - SubDt);
    }
    if (bTcInputActive || PowertrainDsp.TcPulseHoldS > 0.f)
    {
        PowertrainDsp.TcStutterPhase += SubDt / FMath::Max(EngProf.TcCutPeriodSec, 0.012f);
        if (PowertrainDsp.TcStutterPhase >= 1.f)
            PowertrainDsp.TcStutterPhase -= FMath::FloorToFloat(PowertrainDsp.TcStutterPhase);
        const bool bTcCutNow = (PowertrainDsp.TcStutterPhase < PA::TcDutyCycle);
        if (!bTcCutNow && PowertrainDsp.bTcCutting)
        {
            PowertrainDsp.TcPopEnv = 1.0f;
        }
        PowertrainDsp.bTcCutting = bTcCutNow;
        const float TcTarget = bTcCutNow ? FMath::Clamp(FMath::Max(State.TcDriveCut, 0.68f), 0.35f, 1.f) : 0.f;
        PowertrainDsp.TcCutEnv += (1.f - FMath::Exp(-SubDt / PA::TcCutAttackTauSec)) * (TcTarget - PowertrainDsp.TcCutEnv);
    }
    else
    {
        PowertrainDsp.TcStutterPhase = 0.f;
        PowertrainDsp.bTcCutting = false;
        PowertrainDsp.TcCutEnv *= FMath::Exp(-SubDt / PA::TcCutReleaseTauSec);
    }
    PowertrainDsp.TcPopEnv *= FMath::Exp(-SubDt / PA::TcPopDecayTauSec);
    const float TcCutMul = 1.f - FMath::Clamp(PowertrainDsp.TcCutEnv * PA::TcCutMaxDepth, 0.f, PA::TcCutMaxClamp);

    // PopCooldown & lift-off decay (Item 419 Option A: no duplicate overrun pop RNG when Wave 0 backfire contract is active!).
    PopCooldown = FMath::Max(0.f, PopCooldown - SubDt);
    if (!bHasWave0Telemetry && Overrun > 0.28f && Thr < 0.16f && Cut < 0.25f && PopCooldown <= 0.f)
    {
        const float Prob = (0.45f + 1.4f * Overrun + 1.0f * Lift) * EngProf.ExhaustPopProbScale * SubDt;
        if (Rng.NextUnit() < Prob)
        {
            const float PopParity = FMath::Clamp(EngProf.EgoFormantMakeupGain * 1.15f, 0.45f, 1.0f);
            TriggerEgoOneShot(EngProf.ExhaustPopGroup, 0.86f + 0.28f * Rev + 0.08f * Rng.NextSigned(),
                (0.36f + 0.22f * Overrun) * PopParity, 0.50f, true);
            PopCooldown = 0.14f + 0.16f * FMath::Abs(Rng.NextSigned());
        }
    }
    Lift *= FMath::Max(0.f, 1.f - 2.8f * SubDt);

    // Audio 1.3 Pillar 1: ExhaustHeat-coupled internal pipe thermal overrun crackle (zero duplicate Option A flame events).
    const PA::FThermalCrackleSpec CrackSpec = PA::GetThermalCrackleSpec(State.Profile);
    const float HotHeatFrac = (PowertrainDsp.ExhaustHeatSmooth >= 0.f)
        ? Unit((PowertrainDsp.ExhaustHeatSmooth - PA::ExhaustHeatHotLower) / (PA::ExhaustHeatHotFull - PA::ExhaustHeatHotLower))
        : 0.f;
    const float ColdVacuumFrac = (PowertrainDsp.ExhaustHeatSmooth >= 0.f)
        ? Unit((PA::ExhaustHeatColdUpper - PowertrainDsp.ExhaustHeatSmooth) / PA::ExhaustHeatColdUpper)
        : 0.f;
    if (HotHeatFrac > 0.02f && Overrun > PA::OverrunCrackleMinOverrun && FastThrottle < PA::OverrunCrackleMaxThrottle && Cut < 0.25f)
    {
        const float CrackleRateHz = FMath::Lerp(PA::OverrunCrackleBaseRateHz, PA::OverrunCracklePeakRateHz, HotHeatFrac)
            * CrackSpec.RateScale * (0.55f + 0.45f * Overrun) * (0.50f + 0.50f * Rev);
        if (PowertrainDsp.RoughRng.NextUnit() < FMath::Clamp(CrackleRateHz * SubDt, 0.f, 0.72f))
        {
            const float PulseAmp = (0.45f + 0.55f * PowertrainDsp.RoughRng.NextUnit()) * HotHeatFrac * Overrun;
            PowertrainDsp.ThermalCrackleEnv = FMath::Max(PowertrainDsp.ThermalCrackleEnv, PulseAmp);
            PowertrainDsp.ThermalCrackleSubEnv = FMath::Max(PowertrainDsp.ThermalCrackleSubEnv, PulseAmp * 0.85f);
        }
    }
    PowertrainDsp.ThermalCrackleEnv *= FMath::Exp(-SubDt / PA::OverrunCracklePulseDecayS);
    PowertrainDsp.ThermalCrackleSubEnv *= FMath::Exp(-SubDt / (PA::OverrunCracklePulseDecayS * 1.45f));
    if (PowertrainDsp.ThermalCrackleEnv < 0.0008f) PowertrainDsp.ThermalCrackleEnv = 0.f;
    if (PowertrainDsp.ThermalCrackleSubEnv < 0.0008f) PowertrainDsp.ThermalCrackleSubEnv = 0.f;

    // Firing-frequency coupled combustion cycle micro-roughness (updated at 12 kHz control rate).
    const float FiringHz = FMath::Clamp(Rpm * EngProf.PrimaryFiringOrder / PA::SecondsPerMinute, 20.f, 520.f);
    const float RoughDt = Dt * PA::ControlRateSubDiv;
    const float RoughCoef = 1.f - FMath::Exp(-2.f * UE_PI * FiringHz * RoughDt);
    const float ImepCoef = 1.f - FMath::Exp(-2.f * UE_PI * (14.f + 16.f * Rev) * RoughDt);
    const double PitchJitter = 1.0 + double(EngProf.RoughnessPitchDepth * PowertrainDsp.ImepLp);

    // Crank-phase-locked 8-order combustion core via Audio 1.3 Pillar 4 shared template helper.
    const float ClutchBloom = FMath::Lerp(0.54f, 1.0f, ClutchSmooth);
    const float AccelBloom = Unit(FMath::Max(RpmRateSmooth, 0.f) / 6500.f) * 0.12f;
    const float BloomEnv = Unit(LoadSmooth * ClutchBloom + AccelBloom) * (1.f - 0.58f * Overrun);
    const float HalfOrderHz = Rpm / PA::FourStrokeRpmToHalfOrderHz;

    float OrderGain[FCombustionOrderSpec::NumOrders];
    const float EgoCoreNorm = ComputeOrderSpecCoreNorm(EngProf.Orders);
    ComputeCrankOrderGains<true>(EngProf.Orders, EgoCoreNorm, HalfOrderHz, Rate, BloomEnv, Rev, Overrun, CoastZone, ClutchSmooth, OrderGain);

    // Layer B: Real-recording broadband/residual texture lookup (pitch clamp expanded to [0.45, 2.25] -> ZERO 1.45x pitch freeze!).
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
    const double OnPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnLo], 1.f), 0.45f, 2.25f)) * double(RateScale) * PitchJitter * ReboundPitchMul;
    const double OnPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnHi], 1.f), 0.45f, 2.25f)) * double(RateScale) * PitchJitter * ReboundPitchMul;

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
        OffPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffLo], 1.f), 0.45f, 2.25f)) * double(RateScale) * PitchJitter * ReboundPitchMul;
        OffPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffHi], 1.f), 0.45f, 2.25f)) * double(RateScale) * PitchJitter * ReboundPitchMul;
    }

    const FSample* OnSampleLo = Bank->GetSample(EngProf.OnSamples[OnLo]);
    const FSample* OnSampleHi = Bank->GetSample(EngProf.OnSamples[OnHi]);
    const FSample* OffSampleLo = bUseOff ? Bank->GetSample(EngProf.OffSamples[OffLo]) : nullptr;
    const FSample* OffSampleHi = bUseOff ? Bank->GetSample(EngProf.OffSamples[OffHi]) : nullptr;
    const FSample* GbSample = Bank->GetSample(EngProf.GearboxSample);

    // Layer C: Dedicated throttle-coupled intake stem band lookup (expanded [0.45, 2.35] clamp -> zero freeze!).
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
        InPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.IntakeRpms[InLo], 1.f), 0.45f, 2.35f)) * double(RateScale) * PitchJitter * ReboundPitchMul;
        InPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.IntakeRpms[InHi], 1.f), 0.45f, 2.35f)) * double(RateScale) * PitchJitter * ReboundPitchMul;
        InSampleLo = Bank->GetSample(EngProf.IntakeSamples[InLo]);
        InSampleHi = (InHi != InLo) ? Bank->GetSample(EngProf.IntakeSamples[InHi]) : nullptr;
    }

    const float OnWeight = FMath::Cos(OffMix * 0.5f * UE_PI);
    const float OffWeight = FMath::Sin(OffMix * 0.5f * UE_PI) * FMath::Lerp(1.f, EngProf.OffLoadGainScale, Overrun);

    const float IdleFloor = EngProf.IdleFloorBase + EngProf.IdleFloorRise * FMath::SmoothStep(EngProf.MinRpm, 1800.f, Rpm);
    const float RpmBuild = EngProf.RpmBuildBase + EngProf.RpmBuildScale * FMath::Pow(Rev, EngProf.RpmBuildExp);
    const float LoadBoost = EngProf.LoadBoostBase + EngProf.LoadBoostScale * LoadSmooth;
    const float SustainedLimRelief = FMath::Lerp(1.0f, 0.86f, Unit((LimiterHoldSec - 0.40f) / 0.80f));
    const float CutMul = (1.f - EngProf.ShiftCutDepth * Cut)
        * (1.f - EngProf.LimiterCutDepth * SustainedLimRelief * LimiterCut)
        * TcCutMul;
    const float IntakeCutMul = (1.f - EngProf.ShiftCutDepth * Cut)
        * (1.f - EngProf.LimiterCutDepth * 0.65f * LimiterCut);
    // Zone 0 open-clutch coast quiets cleanly above idle RPM (keeps standstill idle audible!).
    const float AboveIdleCoast = FMath::SmoothStep(1800.f, 3200.f, Rpm);
    const float CoastQuietMul = 1.f - 0.38f * CoastZone * (1.f - LoadSmooth) * (1.f - ClutchSmooth) * AboveIdleCoast;
    const float EngGain = (IdleFloor + RpmBuild * LoadBoost) * CoastQuietMul * TorqueBiteMul * ReboundGainMul
        * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;

    // Pressure-coupled asymmetric saturation (tightens with real cylinder torque & clutch engagement).
    const float SatDrive = 1.f + LoadSmooth * ClutchBloom * (EngProf.SatDriveBase + EngProf.SatDriveRev * Rev);
    const float SatAsym = EngProf.SatAsym * LoadSmooth * ClutchBloom * (0.40f + 0.60f * Rev);
    const float SatNorm = 1.f / (1.f + 0.36f * (SatDrive - 1.f));

    // Audio 1.3 Pillar 1: 6-Gear Straight-Cut Mesh Model + Coast-Flank Shift + Zener Twist-Velocity Load Shimmer.
    const bool bUseGearbox = (State.Gear > 0 && State.SpeedKph > PA::GearboxMinSpeedKph && GbSample != nullptr);
    double GbFinalStep = 0.0;
    double GbInputStep = 0.0;
    float GbGain = 0.f;
    float GbCoastBright = 0.f;
    const double MechPitchMod = 1.0 + 0.65 * (PitchJitter - 1.0);
    if (bUseGearbox)
    {
        const float SpeedNorm = Unit(State.SpeedKph / PA::GearboxRefSpeedKph);
        const int32 GearIdx = FMath::Clamp(State.Gear - 1, 0, 5);
        const float PhysRatio = FMath::Max(EngProf.GearRatios[GearIdx], 0.5f);
        const float FinalPitch = FMath::Clamp(
            EngProf.GearboxFinalBasePitch + EngProf.GearboxFinalSpeedSlope * SpeedNorm,
            PA::GearboxPitchMin, PA::GearboxPitchMax);
        const float ToothFactor = FMath::Pow(PhysRatio / 1.48f, 0.42f) * PA::GearMeshPitchBias[GearIdx];
        const float CoastFlankShift = FMath::Lerp(1.f, PA::GearCoastFlankShiftHz[GearIdx], Overrun);
        const float InputPitch = FMath::Clamp(
            (EngProf.GearboxInputBasePitch + EngProf.GearboxInputRpmSlope * (Rpm / 8000.f) * ToothFactor) * CoastFlankShift,
            0.40f, PA::GearboxPitchMax);
        PowertrainDsp.LastGbFinalPitch = FinalPitch;
        PowertrainDsp.LastGbInputPitch = InputPitch;

        GbFinalStep = double(FinalPitch) * double(RateScale) * MechPitchMod;
        GbInputStep = double(InputPitch) * double(RateScale) * MechPitchMod;

        const float AbsDrv = bHasWave0Telemetry
            ? FMath::Abs(SignedDrvSmooth)
            : FMath::Max(LoadSmooth, Overrun * 0.45f);
        const float TwistLoadShimmer = 1.f + PA::GearboxTwistLoadModMax * FMath::Clamp(AbsTwistVel / PA::TwistVelFullScaleRadS, 0.f, 1.f);
        const float ChurnDamp = 1.f - PA::GearOilChurnDamp[GearIdx] * (1.f - SpeedNorm);
        const float GbShiftUnload = 1.f - 0.94f * Cut;
        const float GbClutchScale = FMath::Lerp(0.18f, 1.0f, ClutchSmooth);
        const float GbLoad = (0.12f + 0.88f * AbsDrv) * GbShiftUnload * GbClutchScale * TwistLoadShimmer * ChurnDamp;
        GbGain = Unit(State.SpeedKph / 24.f) * (0.16f + 0.28f * SpeedNorm) * GbLoad
            * (1.f + EngProf.GearboxHoodBoost * State.Hood) * EngProf.GearboxGainScale;
        GbCoastBright = EngProf.GearboxCoastBrightness * Overrun * PA::GearboxCoastBrightScale;
    }
    else
    {
        PowertrainDsp.LastGbFinalPitch = 0.f;
        PowertrainDsp.LastGbInputPitch = 0.f;
    }

    // Twin-turbocharger boost pressure, continuous spool, turbulent air rush & physical -d(TurboBoostNorm)/dt BOV/wastegate flutter.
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

        const float BoostDropDelta = FMath::Max(0.f, PrevTurboBoost - TurboBoost);
        const float BoostDropRate = BoostDropDelta / FMath::Max(SubDt, 1e-4f);
        BoostDumpIntegral = BoostDumpIntegral * FMath::Exp(-SubDt / 0.035f) + BoostDropDelta;

        TurboFlutterCooldown = FMath::Max(0.f, TurboFlutterCooldown - SubDt);
        if (FastThrottle < 0.26f && PrevTurboBoost > 0.22f && TurboFlutterCooldown <= 0.f
            && (BoostDropRate > 1.2f || BoostDumpIntegral > 0.14f))
        {
            const float DumpStrength = FMath::Max(BoostDumpIntegral, BoostDropRate * 0.045f);
            const float DumpScale = FMath::Clamp(0.24f + 0.76f * FMath::SmoothStep(0.08f, 0.65f, DumpStrength), 0.18f, 1.0f);
            const float FlutterPitch = 0.88f + 0.24f * PrevTurboBoost + 0.05f * Rng.NextSigned();
            const float FlutterGain = EngProf.TurboFlutterGain * DumpScale * FMath::SmoothStep(0.20f, 0.90f, PrevTurboBoost);
            TriggerEgoOneShot(EngProf.WastegateFlutterGroup, FlutterPitch, FlutterGain, 0.72f, false);
            TurboFlutterCooldown = 0.34f;
            BoostDumpIntegral = 0.f;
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
        BoostDumpIntegral = 0.f;
    }

    // Sub-block dynamic filter updates (recomputed only when parameter shifts > threshold -> minimal CPU!).
    const float TargetExhaustLpHz = FMath::Max(1150.f, EngProf.ExhaustLpBaseHz - TurboBoost * EngProf.ExhaustLpBoostDropHz);
    if (FMath::Abs(TargetExhaustLpHz - PowertrainDsp.LastExhaustLpHz) > 35.f)
    {
        PowertrainDsp.ExhaustLp.SetLowPass(Rate, TargetExhaustLpHz, EngProf.ExhaustLpQ);
        PowertrainDsp.LastExhaustLpHz = TargetExhaustLpHz;
    }

    // Continuous part-throttle throat filter across full [0..1] load range (no early 0.78 bypass!).
    const float ThroatOpenCurve = FMath::Pow(Unit(LoadSmooth * FMath::Lerp(0.82f, 1.0f, ClutchSmooth)), 0.78f);
    const float TargetThroatHz = FMath::Lerp(
        EngProf.ThroatClosedHz * (1.f - 0.30f * Overrun),
        EngProf.ThroatOpenHz,
        ThroatOpenCurve);
    if (FMath::Abs(TargetThroatHz - PowertrainDsp.LastThroatHz) > 30.f)
    {
        if (TargetThroatHz >= 11500.f)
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

    // Layer C: Instantaneous throttle-body carbon plenum induction (fast 6 ms FastThrottle!).
    const float IntakeOpen = EngProf.IntakeMinFloor
        + (1.f - EngProf.IntakeMinFloor) * FMath::Pow(Unit(FastThrottle), EngProf.IntakeThrottleExp);
    const float IntakePersp = FMath::Lerp(EngProf.IntakeChaseGain, EngProf.IntakeHoodGain, HoodAmt);
    const float IntakeStemGain = IntakeOpen * IntakePersp * (0.36f + 0.64f * FMath::Pow(Rev, 0.65f))
        * IntakeCutMul * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;
    const float IntakeHelmGain = EngProf.IntakeHelmholtzGain * FMath::Pow(Unit(FastThrottle), 1.1f)
        * FMath::Lerp(0.35f, 1.35f, HoodAmt) * (0.35f + 0.65f * Rev) * IntakeCutMul
        * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;
    const bool bUseIntakeStem = (InSampleLo != nullptr && IntakeStemGain > 0.001f);

    // Channel E: Pre-render any active pre-filter exhaust one-shots (relight bark / blip crack / Option A detonation)
    // so they route directly BEFORE Formants -> ExhaustLp -> CabinLp/RearExhaustHoodAtten -> FirConvolver -> WallSlapback!
    float PreExhL[SubBlockMax] = {};
    float PreExhR[SubBlockMax] = {};
    const bool bHasPreExh = OneShotPool.HasActivePreFilterEgo();
    if (bHasPreExh)
    {
        OneShotPool.RenderEgoExhaustPreFilterSubBlock(PreExhL, PreExhR, Count);
    }
    const float PreExhMakeup = FMath::Clamp(EngProf.EgoFormantMakeupGain, 0.65f, 1.15f);

    // Check if any Channel M mechanical transient slots are active (zero overhead when idle).
    bool bHasMech = false;
    for (int32 M = 0; M < FPowertrainDsp::MaxMechSlots; ++M)
    {
        if (PowertrainDsp.MechSlots[M].bActive) { bHasMech = true; break; }
    }
    const float MechPerspGain = FMath::Lerp(PA::MechChaseGain, PA::MechHoodGain, HoodAmt) * (1.f - PA::MechFarAtten * Unit(State.Far));

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    float EgoZoneRevBoost = 0.f;
    if (State.SpatialZone == ESpatialZoneKind::Grandstand)
    {
        EgoZoneRevBoost = 0.18f * FMath::Lerp(1.0f, 0.45f, HoodAmt);
    }
    else if (State.SpatialZone == ESpatialZoneKind::ForestCorridor)
    {
        EgoZoneRevBoost = 0.12f * FMath::Lerp(1.0f, 0.48f, HoodAmt);
    }
    else if (State.SpatialZone == ESpatialZoneKind::ConcreteWall || State.SpatialZone == ESpatialZoneKind::ArmcoBarrier)
    {
        const float Prox = Unit(1.f - State.WallDistanceM / FMath::Max(State.WallMaxDistM, 1.f));
        EgoZoneRevBoost = Prox * 0.16f * State.WallReflScale * FMath::Lerp(1.0f, 0.45f, HoodAmt);
    }
    else if (State.WallDistanceM < State.WallMaxDistM)
    {
        const float Prox = Unit(1.f - State.WallDistanceM / FMath::Max(State.WallMaxDistM, 1.f));
        EgoZoneRevBoost = Prox * 0.14f * State.WallReflScale * FMath::Lerp(1.0f, 0.45f, HoodAmt);
    }
    EgoBus.ReverbSend = FMath::Clamp((GetReflectWet() + EgoZoneRevBoost) * FarRoll, 0.f, 0.85f);

    // Audio 1.1: Route exhaust backfire detonations / shift cracks cleanly into AmbienceReverbBus
    // inside reflective track zones (walls, grandstands, underpasses, forest corridors) so pops echo off structures!
    float BackfireSpatialSend = 0.f;
    if (bHasPreExh && (State.SpatialZone != ESpatialZoneKind::Open || State.WallDistanceM < State.WallMaxDistM || State.UnderpassReverbBoost > 1e-4f))
    {
        const float WallProx = (State.WallDistanceM < State.WallMaxDistM)
            ? Unit(1.f - State.WallDistanceM / FMath::Max(State.WallMaxDistM, 1.f)) : 0.f;
        const float ZoneAmt = (State.SpatialZone == ESpatialZoneKind::UnderpassBridge) ? 0.92f
            : ((State.SpatialZone == ESpatialZoneKind::Grandstand) ? 0.72f
            : ((State.SpatialZone == ESpatialZoneKind::ForestCorridor) ? 0.54f
            : FMath::Max(WallProx * 0.78f * State.WallReflScale, State.UnderpassReverbBoost * 2.4f)));
        BackfireSpatialSend = FMath::Clamp(ZoneAmt * FMath::Lerp(1.0f, 0.72f, HoodAmt), 0.f, 0.95f)
            * (EgoBus.bMuted ? 0.f : FMath::Max(EgoBus.Fader, 0.f));
    }
    float* RevSendBuf = (BackfireSpatialSend > 1e-4f) ? Mixer.GetReverbSendBuffer() : nullptr;
    const bool bUseThrottleSnap = (PowertrainDsp.ThrottleSnapEnv > 0.002f);
    const float ThrottleSnapOutGain = bUseThrottleSnap
        ? (PowertrainDsp.ThrottleSnapEnv * PA::ThrottleSnapMaxGain * SnapSpec.GainScale
            * FMath::Lerp(0.55f, SnapSpec.HoodBias, HoodAmt) * IntakeCutMul * EngProf.MasterEngineGain)
        : 0.f;
    const bool bUseThermalCrackle = (PowertrainDsp.ThermalCrackleEnv > 0.002f);
    const float ThermalCrackleOutGain = bUseThermalCrackle
        ? (PowertrainDsp.ThermalCrackleEnv * CrackSpec.GainScale * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain)
        : 0.f;
    const float ThermalCrackleSubPhaseStep = 2.f * UE_PI * CrackSpec.SubPulseHz * Dt;

    const bool bUseHood = (HoodAmt > 0.001f);
    const bool bUseTurbo = (TurboSample != nullptr && TurboGain > 0.001f);
    const bool bUseTurboAir = (bUseTurbo && TurboAirOutGain > 0.001f);
    const bool bUseOverrunFx = (Overrun > 0.02f);
    const float OverrunHollowMix = Overrun * 0.42f * (0.45f + 0.55f * Rev);
    const float OverrunBurbleLevel = Overrun * EngProf.OverrunBurbleGain * (0.45f + 0.55f * Rev + 0.35f * Lift) * EngGain;
    const float BurbleLpCoef = 1.f - FMath::Exp(-2.f * UE_PI * 190.f * RoughDt);
    const float TcPopLevel = PowertrainDsp.TcPopEnv * 0.24f * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;

    const double CrankInc720 = 0.5 * (double(Rpm) / 60.0) * double(Dt) * PitchJitter * ReboundPitchMul;
    const uint32 PrimaryMult = uint32(FMath::Max(1, FMath::RoundToInt(EngProf.PrimaryFiringOrder * 2.f)));
    const uint32 SubMult = FMath::Max(1u, PrimaryMult >> 1);

    // Sub-block hoisted 32-bit phase accumulators & active-order LUT table (0 double ops, 0 branches per order in hot loop!).
    const uint32 PhaseStart32 = uint32(PowertrainDsp.CrankPhase720 * 4294967296.0);
    const uint32 PhaseStep32 = uint32(CrankInc720 * 4294967296.0 + 0.5);
    uint32 SubPhase32 = PhaseStart32 * SubMult;
    const uint32 SubStep32 = PhaseStep32 * SubMult;
    uint32 Sub3Phase32 = SubPhase32 * 3u;
    const uint32 Sub3Step32 = SubStep32 * 3u;
    const float* RESTRICT LutTable = GSineLut2048.Table;

    int32 ActiveOrderCount = 0;
    uint32 OrdPhaseL[FCombustionOrderSpec::NumOrders];
    uint32 OrdPhaseR[FCombustionOrderSpec::NumOrders];
    uint32 OrdStep[FCombustionOrderSpec::NumOrders];
    float ActiveBaseGain[FCombustionOrderSpec::NumOrders];
    float ActiveEffGain[FCombustionOrderSpec::NumOrders];
    uint8 ActiveOdd[FCombustionOrderSpec::NumOrders];
    for (int32 K = 0; K < FCombustionOrderSpec::NumOrders; ++K)
    {
        if (OrderGain[K] > 0.002f)
        {
            const uint32 Mult = uint32(EngProf.Orders.Order2x[K]);
            OrdStep[ActiveOrderCount] = PhaseStep32 * Mult;
            OrdPhaseL[ActiveOrderCount] = PhaseStart32 * Mult + EngProf.Orders.PhaseOffset[K] + 0x00100000u;
            OrdPhaseR[ActiveOrderCount] = OrdPhaseL[ActiveOrderCount] + EngProf.Orders.StereoPhaseDelta[K];
            ActiveBaseGain[ActiveOrderCount] = OrderGain[K] * EngProf.CoreMixWeight;
            ActiveEffGain[ActiveOrderCount] = ActiveBaseGain[ActiveOrderCount];
            ActiveOdd[ActiveOrderCount] = uint8(K & 1);
            ++ActiveOrderCount;
        }
    }

    // Hoist sample buffer pointers & valid flags once per 32-sample sub-block (eliminates per-sample metadata checks).
    const bool bHasOnLo = (OnSampleLo && OnSampleLo->bLoaded && OnSampleLo->NumFrames >= 4 && OnWLo > 0.002f);
    const bool bHasOnHi = (OnHi != OnLo && OnSampleHi && OnSampleHi->bLoaded && OnSampleHi->NumFrames >= 4 && OnWHi > 0.002f);
    const float* RESTRICT OnLoL = bHasOnLo ? OnSampleLo->Left.GetData() : nullptr;
    const float* RESTRICT OnLoR = bHasOnLo ? OnSampleLo->Right.GetData() : nullptr;
    const int32 OnLoN = bHasOnLo ? OnSampleLo->NumFrames : 0;
    const double OnLoDN = double(OnLoN);
    const float* RESTRICT OnHiL = bHasOnHi ? OnSampleHi->Left.GetData() : nullptr;
    const float* RESTRICT OnHiR = bHasOnHi ? OnSampleHi->Right.GetData() : nullptr;
    const int32 OnHiN = bHasOnHi ? OnSampleHi->NumFrames : 0;
    const double OnHiDN = double(OnHiN);

    const bool bHasOffLo = (bUseOff && OffSampleLo && OffSampleLo->bLoaded && OffSampleLo->NumFrames >= 4 && OffWLo > 0.002f);
    const bool bHasOffHi = (bUseOff && OffHi != OffLo && OffSampleHi && OffSampleHi->bLoaded && OffSampleHi->NumFrames >= 4 && OffWHi > 0.002f);
    const float* RESTRICT OffLoL = bHasOffLo ? OffSampleLo->Left.GetData() : nullptr;
    const float* RESTRICT OffLoR = bHasOffLo ? OffSampleLo->Right.GetData() : nullptr;
    const int32 OffLoN = bHasOffLo ? OffSampleLo->NumFrames : 0;
    const double OffLoDN = double(OffLoN);
    const float* RESTRICT OffHiL = bHasOffHi ? OffSampleHi->Left.GetData() : nullptr;
    const float* RESTRICT OffHiR = bHasOffHi ? OffSampleHi->Right.GetData() : nullptr;
    const int32 OffHiN = bHasOffHi ? OffSampleHi->NumFrames : 0;
    const double OffHiDN = double(OffHiN);

    const bool bHasInLo = (bUseIntakeStem && InSampleLo && InSampleLo->bLoaded && InSampleLo->NumFrames >= 4 && InWLo > 0.002f);
    const bool bHasInHi = (bUseIntakeStem && InSampleHi && InSampleHi->bLoaded && InSampleHi->NumFrames >= 4 && InWHi > 0.002f);
    const float* RESTRICT InLoL = bHasInLo ? InSampleLo->Left.GetData() : nullptr;
    const float* RESTRICT InLoR = bHasInLo ? InSampleLo->Right.GetData() : nullptr;
    const int32 InLoN = bHasInLo ? InSampleLo->NumFrames : 0;
    const double InLoDN = double(InLoN);
    const float* RESTRICT InHiL = bHasInHi ? InSampleHi->Left.GetData() : nullptr;
    const float* RESTRICT InHiR = bHasInHi ? InSampleHi->Right.GetData() : nullptr;
    const int32 InHiN = bHasInHi ? InSampleHi->NumFrames : 0;
    const double InHiDN = double(InHiN);

    const bool bHasGbFast = (bUseGearbox && GbSample && GbSample->bLoaded && GbSample->NumFrames >= 4);
    const float* RESTRICT GbBufL = bHasGbFast ? GbSample->Left.GetData() : nullptr;
    const float* RESTRICT GbBufR = bHasGbFast ? GbSample->Right.GetData() : nullptr;
    const int32 GbN = bHasGbFast ? GbSample->NumFrames : 0;
    const double GbDN = double(GbN);

    const bool bHasTurboFast = (bUseTurbo && TurboSample && TurboSample->bLoaded && TurboSample->NumFrames >= 4);
    const float* RESTRICT TbBufL = bHasTurboFast ? TurboSample->Left.GetData() : nullptr;
    const float* RESTRICT TbBufR = bHasTurboFast ? TurboSample->Right.GetData() : nullptr;
    const int32 TbN = bHasTurboFast ? TurboSample->NumFrames : 0;
    const double TbDN = double(TbN);

    const bool bUseThroatLp = (PowertrainDsp.LastThroatHz < 11500.f);
    const bool bUseIntakeHelm = (IntakeHelmGain > 0.001f);
    const bool bUseTcPop = (TcPopLevel > 0.001f);
    const float TexScaleOn = OnWeight * EngProf.TextureMixWeight;
    const float TexScaleOff = OffWeight * EngProf.TextureMixWeight;

    float Breath = 1.f + RoughDepth * (0.60f * PowertrainDsp.RoughLp2 + 0.40f * PowertrainDsp.ImepLp);
    float MechBreath = 1.f + 0.045f * PowertrainDsp.ImepLp + 0.025f * PowertrainDsp.RoughLp2;
    float EngGainBreath = EngGain * Breath;

    for (int32 I = 0; I < Count; ++I)
    {
        SubPhase32 += SubStep32;
        Sub3Phase32 += Sub3Step32;

        // Firing-frequency combustion cycle micro-roughness & internal overrun burble (12 kHz control rate).
        if ((I & 3) == 0)
        {
            const float NoiseSample = PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.RoughLp1 += RoughCoef * (NoiseSample - PowertrainDsp.RoughLp1);
            PowertrainDsp.RoughLp2 += RoughCoef * (PowertrainDsp.RoughLp1 - PowertrainDsp.RoughLp2);
            PowertrainDsp.ImepLp += ImepCoef * (PowertrainDsp.RoughLp2 - PowertrainDsp.ImepLp);
            Breath = 1.f + RoughDepth * (0.60f * PowertrainDsp.RoughLp2 + 0.40f * PowertrainDsp.ImepLp);
            MechBreath = 1.f + 0.045f * PowertrainDsp.ImepLp + 0.025f * PowertrainDsp.RoughLp2;
            EngGainBreath = EngGain * Breath;
            const float OddEvenTilt = 0.07f * PowertrainDsp.RoughLp2;
            const float EvenMul = 1.f + OddEvenTilt;
            const float OddMul = 1.f - OddEvenTilt;
            for (int32 K = 0; K < ActiveOrderCount; ++K)
            {
                ActiveEffGain[K] = ActiveBaseGain[K] * (ActiveOdd[K] ? OddMul : EvenMul);
            }

            if (bUseOverrunFx)
            {
                const float BNoise = PowertrainDsp.RoughRng.NextSigned();
                PowertrainDsp.OverrunBurbleLp += BurbleLpCoef * (BNoise - PowertrainDsp.OverrunBurbleLp);
                const float Gate = FMath::Max(0.f, PowertrainDsp.RoughLp2 * 1.8f + 0.35f * BNoise - 0.12f);
                PowertrainDsp.OverrunBurbleEnv += 0.22f * (Gate - PowertrainDsp.OverrunBurbleEnv);
            }
            else
            {
                PowertrainDsp.OverrunBurbleEnv *= 0.90f;
            }
        }

        // Layer A: Zero-alloc Crank-Phase-Locked 8-Order Combustion Core (2048-pt constexpr LUT, 0 sinf()).
        float CoreL = 0.f, CoreR = 0.f;
        for (int32 K = 0; K < ActiveOrderCount; ++K)
        {
            OrdPhaseL[K] += OrdStep[K];
            OrdPhaseR[K] += OrdStep[K];
            const float G = ActiveEffGain[K];
            CoreL += G * LutTable[OrdPhaseL[K] >> 21];
            CoreR += G * LutTable[OrdPhaseR[K] >> 21];
        }

        // Layer B: Real-Recording Broadband/Residual Texture (fast linear stereo, phase-welded to 4-stroke bank cycle!).
        const float SubSin = LutTable[(SubPhase32 + 0x00100000u) >> 21];
        const float FiringPulse = 0.90f + 0.10f * SubSin;
        float OnL = 0.f, OnR = 0.f;
        if (bHasOnLo)
        {
            ReadLoopStereoFast(OnLoL, OnLoR, OnLoN, OnLoDN, Gt3OnPos[OnLo], OnPitch0, OnL, OnR);
            OnL *= OnWLo;
            OnR *= OnWLo;
        }
        if (bHasOnHi)
        {
            float L1 = 0.f, R1 = 0.f;
            ReadLoopStereoFast(OnHiL, OnHiR, OnHiN, OnHiDN, Gt3OnPos[OnHi], OnPitch1, L1, R1);
            OnL += L1 * OnWHi;
            OnR += R1 * OnWHi;
        }

        float OffL = 0.f, OffR = 0.f;
        if (bHasOffLo)
        {
            ReadLoopStereoFast(OffLoL, OffLoR, OffLoN, OffLoDN, Gt3OffPos[OffLo], OffPitch0, OffL, OffR);
            OffL *= OffWLo;
            OffR *= OffWLo;
        }
        if (bHasOffHi)
        {
            float L1 = 0.f, R1 = 0.f;
            ReadLoopStereoFast(OffHiL, OffHiR, OffHiN, OffHiDN, Gt3OffPos[OffHi], OffPitch1, L1, R1);
            OffL += L1 * OffWHi;
            OffR += R1 * OffWHi;
        }

        const float RawL = (CoreL + (OnL * TexScaleOn + OffL * TexScaleOff) * FiringPulse) * EngGainBreath;
        const float RawR = (CoreR + (OnR * TexScaleOn + OffR * TexScaleOff) * FiringPulse) * EngGainBreath;

        const float DL = RawL * SatDrive;
        const float DR = RawR * SatDrive;
        // Apply ignition/limiter/TC cut AFTER FastTanh saturation so -16..-21 dB shift cuts remain exact regardless of WOT saturation!
        float EngL = FastTanh(DL + SatAsym * DL * DL) * SatNorm * CutMul;
        float EngR = FastTanh(DR + SatAsym * DR * DR) * SatNorm * CutMul;

        // Zone -1 Negative-Torque Overrun: hollow exhaust-backpressure resonance + internal manifold burble.
        if (bUseOverrunFx)
        {
            float HolL = EngL, HolR = EngR;
            PowertrainDsp.OverrunHollowBp.Process(HolL, HolR);
            const float ColdHollowBoost = 1.f + PA::OverrunColdVacuumGain * ColdVacuumFrac;
            const float BurbleWave = PowertrainDsp.OverrunBurbleLp * PowertrainDsp.OverrunBurbleEnv * OverrunBurbleLevel
                * (0.65f + 0.35f * SubSin) * (1.f - 0.35f * ColdVacuumFrac);
            EngL += HolL * OverrunHollowMix * ColdHollowBoost + BurbleWave;
            EngR += HolR * OverrunHollowMix * ColdHollowBoost + BurbleWave * 0.92f;
        }

        // Bosch MS6.4 TC recovery low-mid exhaust thump (pre-filter).
        if (bUseTcPop)
        {
            const float TcThump = TcPopLevel * SubSin;
            EngL += TcThump;
            EngR += TcThump;
        }

        // Dynamic part-throttle / off-load throat filter (bypassed at WOT for zero extra biquad cycles).
        if (bUseThroatLp)
        {
            PowertrainDsp.ThroatLp.Process(EngL, EngR);
        }

        // Audio 1.3 Pillar 1: ExhaustHeat-coupled hot tailpipe multi-pulse thermal overrun crackle
        // (injected downstream of closed-throttle ThroatLp, upstream of Formants -> ExhaustLp -> CabinLp -> FIR!).
        if (bUseThermalCrackle)
        {
            const float CNzL = PowertrainDsp.RoughRng.NextSigned();
            const float CNzR = 0.65f * CNzL + 0.35f * PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.ThermalCrackleSubPhase += ThermalCrackleSubPhaseStep;
            if (PowertrainDsp.ThermalCrackleSubPhase > 2.f * UE_PI) PowertrainDsp.ThermalCrackleSubPhase -= 2.f * UE_PI;
            const float SubPulse = FMath::Sin(PowertrainDsp.ThermalCrackleSubPhase) * PowertrainDsp.ThermalCrackleSubEnv * 0.55f;
            const float PipeL = FastTanh(PowertrainDsp.ThermalCrackleBpL.Tick(CNzL) * 2.1f + SubPulse) * ThermalCrackleOutGain;
            const float PipeR = FastTanh(PowertrainDsp.ThermalCrackleBpR.Tick(CNzR) * 2.1f + SubPulse) * ThermalCrackleOutGain;
            EngL += PipeL;
            EngR += PipeR;
        }

        // Channel E: Inject pre-filter exhaust relight / blip crack / Option A backfire detonation BEFORE
        // Formants -> ExhaustLp -> CabinLp / RearExhaustHoodAtten -> FirConvolver -> WallSlapback!
        if (bHasPreExh)
        {
            const float BfL = PreExhL[I] * PreExhMakeup;
            const float BfR = PreExhR[I] * PreExhMakeup;
            EngL += BfL;
            EngR += BfR;
            if (RevSendBuf)
            {
                RevSendBuf[I] += 0.5f * (BfL + BfR) * BackfireSpatialSend;
            }
        }

        // Stationary gentle physical cavity formant bank (<= +/-7 dB) + boost-coupled HF LP.
        PowertrainDsp.Formants[0].Process(EngL, EngR);
        PowertrainDsp.Formants[1].Process(EngL, EngR);
        PowertrainDsp.Formants[2].Process(EngL, EngR);
        PowertrainDsp.ExhaustLp.Process(EngL, EngR);

        // Layer C: Dedicated throttle-body carbon plenum intake (fast 6 ms stem + crank-locked Helmholtz pulse).
        float StemInL = 0.f, StemInR = 0.f;
        if (bHasInLo)
        {
            ReadLoopStereoFast(InLoL, InLoR, InLoN, InLoDN, Gt3IntakePos[InLo], InPitch0, StemInL, StemInR);
            StemInL *= InWLo;
            StemInR *= InWLo;
        }
        if (bHasInHi)
        {
            float I1L = 0.f, I1R = 0.f;
            ReadLoopStereoFast(InHiL, InHiR, InHiN, InHiDN, Gt3IntakePos[InHi], InPitch1, I1L, I1R);
            StemInL += I1L * InWHi;
            StemInR += I1R * InWHi;
        }
        if (bUseIntakeStem)
        {
            const float InMod = IntakeStemGain * Breath;
            StemInL *= InMod;
            StemInR *= InMod;
        }
        if (bUseIntakeHelm)
        {
            // Bank-firing carbon-plenum Helmholtz resonance (SubMult = half primary order, e.g. 2.5x on V10 / 2.0x on V8)
            // delivers deep instantaneous throttle-snap induction chest without narrowband primary-order buildup.
            const float Helm = (0.78f * LutTable[(SubPhase32 + 0x20100000u) >> 21]
                              + 0.22f * LutTable[(Sub3Phase32 + 0x00100000u) >> 21]) * IntakeHelmGain * Breath;
            StemInL += Helm;
            StemInR += Helm * 0.96f;
        }
        if (bUseThrottleSnap)
        {
            // Audio 1.3 Pillar 1: Immediate throttle-snap carbon airbox induction burst (arrives ahead of exhaust swell).
            float SnL = PowertrainDsp.RoughRng.NextSigned();
            float SnR = 0.72f * SnL + 0.28f * PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.ThrottleSnapBp.Process(SnL, SnR);
            const float SnapPulse = (0.65f + 0.35f * SubSin) * ThrottleSnapOutGain;
            StemInL += FastTanh(SnL * 1.65f) * SnapPulse;
            StemInR += FastTanh(SnR * 1.65f) * SnapPulse;
        }

        // Engine-placement perspective matrix (Front/Mid/Rear cabin occlusion + cavity resonance + carbon plenum intake).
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

        // Dual-Shaft Physical Straight-Cut Gearbox Whine (Final-Drive + Input/Layshaft + Coast-Flank +12% Brightness).
        float GbL = 0.f, GbR = 0.f;
        if (bHasGbFast)
        {
            float FinL = 0.f, FinR = 0.f;
            float InpL = 0.f, InpR = 0.f;
            ReadLoopStereoFast(GbBufL, GbBufR, GbN, GbDN, Gt3GearboxPos, GbFinalStep, FinL, FinR);
            ReadLoopStereoFast(GbBufL, GbBufR, GbN, GbDN, Gt3GearboxInputPos, GbInputStep, InpL, InpR);
            // Coast-flank whine inversion shifts input/final balance slightly brighter & applies +12% HF shelf tilt.
            const float InpShare = 0.56f + 0.10f * Overrun;
            const float FinShare = 1.f - InpShare;
            GbL = FinL * FinShare + InpL * InpShare;
            GbR = FinR * FinShare + InpR * InpShare;
            if (GbCoastBright > 0.002f)
            {
                const float DiffL = GbL - PowertrainDsp.GbCoastPrevL;
                const float DiffR = GbR - PowertrainDsp.GbCoastPrevR;
                PowertrainDsp.GbCoastPrevL = GbL;
                PowertrainDsp.GbCoastPrevR = GbR;
                GbL += DiffL * GbCoastBright;
                GbR += DiffR * GbCoastBright;
            }
            else
            {
                PowertrainDsp.GbCoastPrevL = GbL;
                PowertrainDsp.GbCoastPrevR = GbR;
            }
            const float GbMod = GbGain * MechBreath;
            GbL *= GbMod;
            GbR *= GbMod;
        }

        // Twin-Turbocharger continuous compressor spool + pressurized air rush (0 cycles on NA profiles).
        float TbL = 0.f, TbR = 0.f;
        if (bHasTurboFast)
        {
            ReadLoopStereoFast(TbBufL, TbBufR, TbN, TbDN, Gt3TurboSpoolPos, TurboStep, TbL, TbR);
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

        // Channel M: Pitchless Mechanical Dog-Ring / Pneumatic Actuator / Driveline Lash direct to EgoBus!
        float MechL = 0.f, MechR = 0.f;
        if (bHasMech)
        {
            for (int32 M = 0; M < FPowertrainDsp::MaxMechSlots; ++M)
            {
                FPowertrainDsp::FMechSlot& Slot = PowertrainDsp.MechSlots[M];
                if (!Slot.bActive) continue;
                const float T = Slot.Time;
                if (T >= Slot.Duration)
                {
                    Slot.bActive = false;
                    continue;
                }
                Slot.Time += Dt;
                const float Atk = (T < PA::MechAttackSec) ? (T * PA::MechAttackInv) : 1.f;
                const float Tail = Unit((Slot.Duration - T) / PA::MechTailFadeSec);
                const float Nz = PowertrainDsp.RoughRng.NextSigned();
                const float LoSig = Slot.LowBp.Tick(Nz) * FMath::Exp(-Slot.LowDecay * T) * Slot.LowWeight * PA::MechLowOutGain;
                const float HiSig = Slot.HighBp.Tick(Nz) * FMath::Exp(-Slot.HighDecay * T) * Slot.HighWeight * PA::MechHighOutGain;
                const float Sig = (LoSig + HiSig) * Atk * Tail * Slot.Gain * MechPerspGain;
                MechL += Sig;
                MechR += Sig * PA::MechRightPanScale;
            }
        }

        EgoBus.BufL[I] += OutEngL + GbL + TbL + MechL;
        EgoBus.BufR[I] += OutEngR + GbR + TbR + MechR;
    }

    // Audio 1.2 Pillar 2: Multi-plate sintered carbon clutch chatter (0 cycles when ClutchEngagement locked)
    // and Hood 45-115 Hz carbon-monocoque structural chest resonance (0 cycles in Chase view!).
    {
        namespace DA = DrivelineAcoustics;
        const float HoodAmtP2 = Unit(State.Hood);
        if (PowertrainDsp.ClutchChatterEnv > 0.001f)
        {
            const float GrainCoef = 1.f - FMath::Exp(-2.f * UE_PI * DA::ClutchGrainLpHz * Dt);
            const float ChatGain = PowertrainDsp.ClutchChatterEnv * DA::ClutchMasterGain
                * FMath::Lerp(1.f, DA::ClutchHoodBoost, HoodAmtP2);
            for (int32 I = 0; I < Count; ++I)
            {
                const float Nz = PowertrainDsp.RoughRng.NextSigned();
                PowertrainDsp.ClutchGrainLp += GrainCoef * (Nz - PowertrainDsp.ClutchGrainLp);
                const float GrainMod = 0.65f + 0.55f * FMath::Clamp(PowertrainDsp.ClutchGrainLp * 3.8f, -0.8f, 1.f);
                const float DryChatter = (0.75f * PowertrainDsp.ClutchChatterBp0.Tick(Nz)
                                        + 0.55f * PowertrainDsp.ClutchChatterBp1.Tick(Nz)) * GrainMod * ChatGain;
                EgoBus.BufL[I] += DryChatter;
                EgoBus.BufR[I] += DryChatter * 0.94f;
            }
        }

        PowertrainDsp.MonocoqueExciteEnv *= FMath::Exp(-SubDt / DA::MonocoqueExciteDecaySec);
        if (HoodAmtP2 > 0.02f)
        {
            const float LsdLock = FMath::Clamp(State.LsdLockTorqueNorm, 0.f, 1.5f);
            // Multiply by CutMul so ignition shift-cuts stay razor-dry with zero low-frequency ringdown bleed!
            const float MonoDrive = HoodAmtP2 * CutMul * (DA::MonocoqueBaseGain * LoadSmooth
                + DA::MonocoqueShiftExcite * PowertrainDsp.MonocoqueExciteEnv
                + DA::MonocoqueLsdExcite * LsdLock);
            if (MonoDrive > 0.002f)
            {
                for (int32 I = 0; I < Count; ++I)
                {
                    // Excite carbon-tub 45-115 Hz structural mode with combustion-coupled vibration + broadband chassis noise.
                    const float Vib = PowertrainDsp.RoughLp1 * 0.55f + PowertrainDsp.RoughRng.NextSigned() * 0.22f;
                    const float SubL = PowertrainDsp.MonocoqueSubBpL.Tick(EgoBus.BufL[I] * 0.45f + Vib);
                    const float SubR = PowertrainDsp.MonocoqueSubBpR.Tick(EgoBus.BufR[I] * 0.45f + Vib * 0.96f);
                    EgoBus.BufL[I] += FastTanh(SubL * 1.4f) * MonoDrive * 0.28f;
                    EgoBus.BufR[I] += FastTanh(SubR * 1.4f) * MonoDrive * 0.28f;
                }
            }
        }
    }

    PowertrainDsp.CrankPhase720 += CrankInc720 * double(Count);
    PowertrainDsp.CrankPhase720 -= FMath::FloorToDouble(PowertrainDsp.CrankPhase720);
}

void FVoice::RenderEvPowertrainSubBlock(int32 Count)
{
    const FEvAudioProfile& EvProf = GetEvAudioProfile();

    // Stationary 4-band SU7 Ultra EV housing formant bank (data-driven via FEvAudioProfile).
    if (!PowertrainDsp.bEvFiltersInit)
    {
        for (int32 K = 0; K < FEvAudioProfile::NumFormants; ++K)
        {
            PowertrainDsp.EvFormants[K].Reset();
            PowertrainDsp.EvFormants[K].SetPeaking(Rate,
                EvProf.HousingFormants[K].Hz, EvProf.HousingFormants[K].Q, EvProf.HousingFormants[K].GainDb);
        }
        PowertrainDsp.EvHousingLp.Reset();
        PowertrainDsp.EvHousingLp.SetLowPass(Rate, EvProf.HousingLpHz, 0.7071f);
        PowertrainDsp.EvCabinRes.Reset();
        PowertrainDsp.LastEvCabinResDb = -100.f;
        PowertrainDsp.bEvFiltersInit = true;
    }

    const float SubDt = Dt * float(Count);
    const float SubSlow = 1.f - FMath::Exp(-SubDt * 26.f);

    const float SpeedKph = FMath::Clamp(State.SpeedKph, 0.f, 380.f);
    const float SpeedNorm = Unit(SpeedKph / EvProf.RefMaxSpeedKph);
    const float MotorRpm = (State.MotorRpm > 10.f) ? State.MotorRpm : (SpeedNorm * EvProf.MaxMotorRpm);
    const float MotorNorm = Unit(MotorRpm / EvProf.MaxMotorRpm);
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
    const float HiGain = HiFade * (0.36f + 0.82f * MotorNorm) * (0.28f + 0.96f * LoadSmooth) * (1.f - 0.32f * Overrun);

    const double TqStep = double(FMath::Clamp(0.50f + 1.55f * MotorNorm, 0.48f, 2.10f)) * double(RateScale);
    const float TqGain = LoadSmooth * LoadSmooth * (0.18f + 0.58f * Unit(SpeedKph / 25.f));

    const double RgStep = double(FMath::Clamp(0.52f + 1.65f * MotorNorm * (1.f - 0.08f * Overrun), 0.45f, 2.20f)) * double(RateScale);
    const float RgGain = Overrun * Unit(SpeedKph / 12.f) * (0.50f + 0.32f * MotorNorm);

    // Torque-stepped 800V SiC inverter carrier with Spread-Spectrum Frequency Modulation (SSFM).
    const float SicCarrierHz = (MotorNorm < EvProf.SicMidThresholdNorm) ? EvProf.SicCarrierLoHz
        : ((MotorNorm < EvProf.SicHiThresholdNorm) ? EvProf.SicCarrierMidHz : EvProf.SicCarrierHiHz);
    const float SicSpreadHz = (MotorNorm >= EvProf.SicHiThresholdNorm) ? EvProf.SicSpreadHiHz : EvProf.SicSpreadLoHz;
    const float SicHighSpdAtten = 1.f - EvProf.SicHighSpdAttenMax * FMath::SmoothStep(EvProf.SicHiThresholdNorm, 0.95f, MotorNorm);
    const float StatorGrowlHz = EvProf.StatorBaseHz + EvProf.StatorSpanHz * MotorNorm;
    const float StatorPhaseStep = 2.f * UE_PI * StatorGrowlHz * Dt;
    const float MovingEv = Unit(SpeedKph / 8.f);
    const float SicCarrierGain = MovingEv * (EvProf.SicBaseGain + EvProf.SicLoadGain * FMath::Max(LoadSmooth, Overrun * 0.8f)) * SicHighSpdAtten;
    const float StatorGrowlGain = MovingEv * LoadSmooth * LoadSmooth * EvProf.StatorGrowlGain;

    const float EvCtrlDt = Dt * 4.f;
    const float EvSicWanderCoef = 1.f - FMath::Exp(-2.f * UE_PI * EvProf.SicWanderLpHz * EvCtrlDt);
    const float EvDriftCoef = 1.f - FMath::Exp(-2.f * UE_PI * EvProf.MotorDriftLpHz * EvCtrlDt);
    const float EvSweepRate = EvProf.SicSweepRateHz * EvCtrlDt;
    const float HighSpdBeatDepth = EvProf.HighSpdBeatDepth * FMath::SmoothStep(0.55f, 0.90f, MotorNorm);
    float SicPhaseStep = 2.f * UE_PI * SicCarrierHz * Dt;
    float EvMotorBreath = 1.f;
    double LowStepMod = LowStep;
    double HiStepMod = HiStep;
    double TqStepMod = TqStep;

    const float HoodAmt = Unit(State.Hood);
    const float TargetEvCabDb = EvProf.CabinResMaxDb * HoodAmt;
    if (FMath::Abs(TargetEvCabDb - PowertrainDsp.LastEvCabinResDb) > 0.12f)
    {
        PowertrainDsp.EvCabinRes.SetPeaking(Rate, EvProf.CabinResHz, EvProf.CabinResQ, TargetEvCabDb);
        PowertrainDsp.LastEvCabinResDb = TargetEvCabDb;
    }

    const float CabinBoost = 1.f + EvProf.CabinBoostHood * HoodAmt;
    const float FarRoll = 1.f - 0.18f * Unit(State.Far);

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    EgoBus.ReverbSend = GetReflectWet() * FarRoll * EvProf.ReverbParityScale;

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

        PowertrainDsp.EvFormants[0].Process(L, R);
        PowertrainDsp.EvFormants[1].Process(L, R);
        PowertrainDsp.EvFormants[2].Process(L, R);
        PowertrainDsp.EvHousingLp.Process(L, R);
        if (HoodAmt > 0.001f)
            PowertrainDsp.EvCabinRes.Process(L, R);

        const float Mid = 0.5f * (L + R);
        const float Side = 0.5f * (L - R);
        EgoBus.BufL[I] += Mid + EvProf.StereoSideKeep * Side;
        EgoBus.BufR[I] += Mid - EvProf.StereoSideKeep * Side;
    }
}
}
