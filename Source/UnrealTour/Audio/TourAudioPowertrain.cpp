#include "TourSound.h"
#include "TourAudioChassisProfile.h"
#include "TourAudioPowertrainProfile.h"

namespace TourSound
{
using namespace TourAudio;

void FVoice::RenderEgoPowertrainSubBlock(int32 Count)
{
    namespace PA = PowertrainAcoustics;
    namespace PS = PowertrainSynthTuning;
    const float HoodAmt = (State.Profile == EVehicleProfile::EV_SU7Ultra) ? Unit(State.Hood) : Unit(Persp.Enclosure);

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    if (State.Profile == EVehicleProfile::EV_SU7Ultra)
    {
        // Strict Xiaomi SU7 Ultra EV isolation: preserve legacy FirConvolver path 100% untouched.
        if (PowertrainDsp.LastFirProfile != State.Profile || FMath::Abs(HoodAmt - PowertrainDsp.LastFirHood) > PA::FirHoodRetuneThresh)
        {
            if (PowertrainDsp.LastFirProfile != State.Profile)
                PowertrainDsp.FirConvolver.Reset();
            PowertrainDsp.FirConvolver.SetKernel(State.Profile, HoodAmt);
            PowertrainDsp.LastFirProfile = State.Profile;
            PowertrainDsp.LastFirHood = HoodAmt;
        }
        RenderEvPowertrainSubBlock(Count);
        PowertrainDsp.FirConvolver.ProcessBlock(EgoBus.BufL, EgoBus.BufR, Count);
    }
    else
    {
        // Audio 4.0 Wave 4.0B: Lock-free zero-alloc 2048-tap (42.67 ms) partitioned modal IR convolver
        // crossfading smoothly between Exterior canister/diffuser (Close/Far/Roof/Bumper) and Interior
        // carbon-monocoque cabin (Onboard/Hood) via Persp.Enclosure, applied selectively to Node B + Node C.
        PowertrainDsp.PartitionedIrConvolver.SetProfileAndBlend(State.Profile, HoodAmt);
        RenderGt3PowertrainSubBlock(Count);
    }

    // Wave 3 / Monza + Audio 2.1 Pillar D Wall Slapback Deduplication:
    // Always maintain WallSlapGain & WallSlapDelaySamples telemetry for diagnostic/test parity,
    // but skip FWallSlapbackDelay.ProcessBlock whenever Ambience > 0.001 so FHadamardFdnReverb8
    // serves as the single authoritative asymmetric L/R wall reflection path (zero double-slapback!).
    const float SafeWallDistM = FMath::IsFinite(State.WallDistanceM) ? FMath::Max(State.WallDistanceM, PS::WallSlapMinDistM) : PS::WallSlapFarFallbackM;
    const float MaxWallDistM = FMath::IsFinite(State.WallMaxDistM)
        ? FMath::Clamp(State.WallMaxDistM, WallSlapbackMaxDistM, PS::WallSlapMaxDistClampM) : WallSlapbackMaxDistM;
    const float ReflScale = FMath::IsFinite(State.WallReflScale)
        ? FMath::Clamp(State.WallReflScale, PS::WallSlapReflScaleMin, PS::WallSlapReflScaleMax) : 1.f;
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
    const float SlapCoef = ComputeRateEnvCoef(SubDt, PA::WallSlapSmoothRateHz);
    const float PrevGainL = PowertrainDsp.WallSlapGainL;
    const float PrevGainR = PowertrainDsp.WallSlapGainR;
    const float PrevDelay = PowertrainDsp.WallSlapDelaySamples;

    PowertrainDsp.WallSlapGain += SlapCoef * (TargetSlapGain - PowertrainDsp.WallSlapGain);
    if (!bNearWall && PowertrainDsp.WallSlapGain < PS::WallSlapGainEps)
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
        const float Theta = (SafePan * PA::WallSlapPanSpread + 1.f) * PS::QuarterPi;
        const float NextGainL = PowertrainDsp.WallSlapGain * FMath::Cos(Theta) * PS::Sqrt2;
        const float NextGainR = PowertrainDsp.WallSlapGain * FMath::Sin(Theta) * PS::Sqrt2;
        PowertrainDsp.WallSlapGainL = NextGainL;
        PowertrainDsp.WallSlapGainR = NextGainR;

        if (State.Ambience <= 0.001f)
        {
            PowertrainDsp.WallSlapback.ProcessBlock(
                EgoBus.BufL, EgoBus.BufR, Count, Rate,
                PowertrainDsp.WallSlapback.bDirty ? PrevDelay : PowertrainDsp.WallSlapDelaySamples,
                PowertrainDsp.WallSlapDelaySamples,
                PrevGainL, NextGainL, PrevGainR, NextGainR);
        }
        else
        {
            PowertrainDsp.WallSlapback.ClearIfDirty();
        }
    }
}

void FVoice::RenderGt3PowertrainSubBlock(int32 Count)
{
    namespace PA = PowertrainAcoustics;
    namespace PS = PowertrainSynthTuning;
    const FEngineAudioProfile& EngProf = GetEngineAudioProfile(State.Profile);
    const float SubDt = Dt * float(Count);
    const float SubFast = ComputeRateEnvCoef(SubDt, PA::SubFastRateHz);

    if (PowertrainDsp.LastProfile != State.Profile)
    {
        PowertrainDsp.Waveguide.Reset(0x952ce931u ^ (uint32(State.Profile) * 2654435761u));
        PowertrainDsp.EgoPrimarySimd.Reset();
        PowertrainDsp.Waveguide.EnsureConfigured(State.Profile, Rate);
        for (int32 FIdx = 0; FIdx < FEngineAudioProfile::NumFormants; ++FIdx)
        {
            PowertrainDsp.Formants[FIdx].Reset();
            PowertrainDsp.Formants[FIdx].SetPeaking(Rate,
                EngProf.Formants[FIdx].Hz, EngProf.Formants[FIdx].Q, EngProf.Formants[FIdx].GainDb);
        }
        PowertrainDsp.ExhaustLp.Reset();
        PowertrainDsp.ThroatLp.Reset();
        PowertrainDsp.CabinLp.Reset();
        PowertrainDsp.CabinLp.SetLowPass(Rate, EngProf.CabinLpHz, PS::ButterworthQ);
        PowertrainDsp.CabinRes.Reset();
        PowertrainDsp.IntakeBp.Reset();
        PowertrainDsp.IntakeBp.SetBandPass(Rate, EngProf.IntakeBandLoHz, EngProf.IntakeBandHiHz);
        PowertrainDsp.TurboAirBp.Reset();
        if (EngProf.bTurbocharged && EngProf.TurboAirGain > PS::SnapActiveEps)
            PowertrainDsp.TurboAirBp.SetBandPass(Rate, EngProf.TurboAirBandLoHz, EngProf.TurboAirBandHiHz);
        else
            PowertrainDsp.TurboAirBp.SetBypass();

        PowertrainDsp.OverrunHollowBp.Reset();
        PowertrainDsp.OverrunHollowBp.SetBandPass(Rate,
            EngProf.OverrunHollowHz * PS::OverrunHollowLoMul, EngProf.OverrunHollowHz * PS::OverrunHollowHiMul);

        const PA::FThrottleSnapSpec SnapSpec = PA::GetThrottleSnapSpec(State.Profile);
        PowertrainDsp.ThrottleSnapBp.Reset();
        PowertrainDsp.ThrottleSnapBp.SetBandPass(Rate, SnapSpec.BandLoHz, SnapSpec.BandHiHz);

        const PA::FThermalCrackleSpec CrackSpec = PA::GetThermalCrackleSpec(State.Profile);
        PowertrainDsp.ThermalCrackleBpL.Reset();
        PowertrainDsp.ThermalCrackleBpR.Reset();
        PowertrainDsp.ThermalCrackleBpL.Tune(Rate, CrackSpec.CenterHz, CrackSpec.Q);
        PowertrainDsp.ThermalCrackleBpR.Tune(Rate, CrackSpec.CenterHz * PS::CrackleRightDetune, CrackSpec.Q);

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

    const float RawThrActual = (State.EngineThrottleActual >= 0.f && FMath::IsFinite(State.EngineThrottleActual))
        ? Unit(State.EngineThrottleActual)
        : Unit(FMath::Max(RawThrottle, PS::LegacyBlipThrottleScale * Blip));
    const float SubThr6ms = ComputeTauEnvCoef(SubDt, PA::FastThrottleTauSec);
    PowertrainDsp.PrevFastThrottle = FastThrottle;
    FastThrottle += SubThr6ms * (RawThrActual - FastThrottle);

    const PA::FThrottleSnapSpec SnapSpec = PA::GetThrottleSnapSpec(State.Profile);
    const float FastThrottleRate = FMath::Max(0.f, (FastThrottle - PowertrainDsp.PrevFastThrottle) / FMath::Max(SubDt, 1e-4f));
    PowertrainDsp.ThrottleSnapCooldown = FMath::Max(0.f, PowertrainDsp.ThrottleSnapCooldown - SubDt);
    if (FastThrottleRate > PA::ThrottleSnapRateThresh && PowertrainDsp.ThrottleSnapCooldown <= 0.f)
    {
        const float SnapNorm = Unit((FastThrottleRate - PA::ThrottleSnapRateThresh) / (PA::ThrottleSnapRateFull - PA::ThrottleSnapRateThresh));
        const float SnapAmp = (PS::SnapBaseAmp + PS::SnapSpanAmp * SnapNorm) * (PS::SnapRevBase + PS::SnapRevSpan * Rev);
        PowertrainDsp.ThrottleSnapEnv = FMath::Max(PowertrainDsp.ThrottleSnapEnv, SnapAmp);
        PowertrainDsp.ThrottleSnapCooldown = PA::ThrottleSnapCooldownSec;
    }
    PowertrainDsp.ThrottleSnapEnv *= FMath::Exp(-SubDt / FMath::Max(SnapSpec.DecaySec, PS::SnapMinDecaySec));
    if (PowertrainDsp.ThrottleSnapEnv < PS::SnapActiveEps) PowertrainDsp.ThrottleSnapEnv = 0.f;

    const float TargetLoad = (State.EngineTorqueNorm >= 0.f && FMath::IsFinite(State.EngineTorqueNorm))
        ? Unit(State.EngineTorqueNorm)
        : Unit(Thr * (PS::LegacyThrottleLoadBase + PS::LegacyForwardGLoadScale * FMath::Max(State.ForwardG, 0.f)) + PS::LegacyBlipThrottleScale * Blip);
    const float LoadTau = (TargetLoad >= LoadSmooth) ? PA::LoadAttackTauSec : PA::LoadReleaseTauSec;
    LoadSmooth += ComputeTauEnvCoef(SubDt, LoadTau) * (TargetLoad - LoadSmooth);

    const float LegacyOverrunWant = Unit((Rev - PS::LegacyOverrunRevBase) * PS::LegacyOverrunRevSlope) * Unit(1.f - PS::LegacyOverrunThrSlope * Thr);
    const float TargetClutch = bHasWave0Telemetry
        ? Unit(State.ClutchEngagement)
        : ((State.Gear <= 0) ? 0.f : ((Blip > PS::LegacyBlipGate) ? PS::LegacyBlipClutch : 1.f));
    ClutchSmooth += SubThr6ms * (TargetClutch - ClutchSmooth);

    const float TargetSignedDrv = bHasWave0Telemetry
        ? FMath::Clamp(State.SignedDrivelineTorqueNorm, -1.f, 1.f)
        : ((State.Gear <= 0 || Cut > PS::LegacyCutGate || Blip > PS::LegacyBlipGate)
            ? 0.f
            : FMath::Clamp(TargetLoad - LegacyOverrunWant * PS::LegacyOverrunDrvScale, -1.f, 1.f));
    const float SignedDrvTau = (FMath::Abs(TargetSignedDrv) >= FMath::Abs(SignedDrvSmooth))
        ? PA::SignedDrvAttackTauSec : PA::SignedDrvReleaseTauSec;
    SignedDrvSmooth += ComputeTauEnvCoef(SubDt, SignedDrvTau) * (TargetSignedDrv - SignedDrvSmooth);

    RpmRateSmooth += ComputeTauEnvCoef(SubDt, PA::RpmRateSmoothTauSec) * (State.RpmRatePerSec - RpmRateSmooth);

    const float DriveZone = Unit((SignedDrvSmooth - PS::DriveZoneOffset) / PS::DriveZoneSpan) * Unit((ClutchSmooth - PS::DriveClutchOffset) / PS::DriveClutchSpan);
    const float OverrunTarget = bHasWave0Telemetry
        ? (Unit((-SignedDrvSmooth - PS::OverrunZoneOffset) / PS::OverrunZoneSpan) * Unit((ClutchSmooth - PS::OverrunClutchOffset) / PS::OverrunClutchSpan) * Unit((Rpm - EngProf.RevBaseRpm) / PS::OverrunRpmSpan))
        : LegacyOverrunWant;
    const float OverrunTau = (OverrunTarget >= Overrun) ? EngProf.OverrunEvacTauSec : PA::OverrunReleaseTauSec;
    Overrun += ComputeTauEnvCoef(SubDt, FMath::Max(OverrunTau, PS::OverrunMinTauSec)) * (OverrunTarget - Overrun);
    const float CoastZone = Unit((1.f - DriveZone) * (1.f - Overrun));

    if (State.ExhaustHeat >= 0.f && FMath::IsFinite(State.ExhaustHeat))
    {
        const float TargetHeat = Unit(State.ExhaustHeat);
        if (PowertrainDsp.ExhaustHeatSmooth < 0.f)
            PowertrainDsp.ExhaustHeatSmooth = TargetHeat;
        else
            PowertrainDsp.ExhaustHeatSmooth += ComputeTauEnvCoef(SubDt, PA::ExhaustHeatSmoothTauSec) * (TargetHeat - PowertrainDsp.ExhaustHeatSmooth);
    }
    else
    {
        PowertrainDsp.ExhaustHeatSmooth = -1.f;
    }

    LashDebounceS = FMath::Max(0.f, LashDebounceS - SubDt);
    if (State.Gear > 0 && ClutchSmooth > PS::LashClutchGate)
    {
        namespace DA = DrivelineAcoustics;
        const float AbsDrv = FMath::Abs(SignedDrvSmooth);
        PowertrainDsp.PrevSignedDrvPeak = FMath::Max(
            PowertrainDsp.PrevSignedDrvPeak * FMath::Exp(-SubDt / PS::LashPeakDecaySec), AbsDrv);
        const int32 LashGearIdx = FMath::Clamp(State.Gear - 1, 0, 5);
        const float GearLev = DA::LashGearScale[LashGearIdx];
        auto ComputeLashGain = [&](float NewMag) -> float
        {
            const float StepMag = FMath::Clamp(
                (PowertrainDsp.PrevSignedDrvPeak + NewMag) / FMath::Max(DA::LashTorqueStepRef, 0.1f), 0.f, PS::LashStepMax);
            const float Scaled = FMath::Lerp(DA::LashMinGain, DA::LashMaxGain, FMath::SmoothStep(PS::LashSmoothLo, PS::LashSmoothHi, StepMag * GearLev));
            return FMath::Clamp(Scaled, DA::LashMinGain, DA::LashMaxGain);
        };

        if (SignedDrvSmooth >= PS::LashPosCross)
        {
            if (DrivelineTorqueSign == int8(-1) && LashDebounceS <= 0.f)
            {
                const float Gain = ComputeLashGain(AbsDrv);
                TriggerMechTransient(2u, Gain);
                PowertrainDsp.MonocoqueExciteEnv = FMath::Max(PowertrainDsp.MonocoqueExciteEnv, Gain * PS::LashMonoPosScale);
                ++DrivelineLashTriggers;
                LashDebounceS = DA::LashDebounceSec;
                PowertrainDsp.PrevSignedDrvPeak = AbsDrv;
            }
            DrivelineTorqueSign = int8(1);
        }
        else if (SignedDrvSmooth <= PS::LashNegCross)
        {
            if (DrivelineTorqueSign == int8(1) && LashDebounceS <= 0.f)
            {
                const float Gain = ComputeLashGain(AbsDrv);
                TriggerMechTransient(2u, Gain);
                PowertrainDsp.MonocoqueExciteEnv = FMath::Max(PowertrainDsp.MonocoqueExciteEnv, Gain * PS::LashMonoNegScale);
                ++DrivelineLashTriggers;
                LashDebounceS = DA::LashDebounceSec;
                PowertrainDsp.PrevSignedDrvPeak = AbsDrv;
            }
            DrivelineTorqueSign = int8(-1);
        }
    }
    else if (State.Gear <= 0 || ClutchSmooth < PS::DriveClutchOffset)
    {
        DrivelineTorqueSign = int8(0);
        PowertrainDsp.PrevSignedDrvPeak = 0.f;
    }

    {
        namespace DA = DrivelineAcoustics;
        float TargetClutchChatter = 0.f;
        if (State.Gear > 0 && ClutchSmooth > DA::ClutchChatterLo && ClutchSmooth < DA::ClutchChatterHi)
        {
            const float BandIn  = FMath::SmoothStep(DA::ClutchChatterLo, PS::ClutchChatterInHi, ClutchSmooth);
            const float BandOut = 1.f - FMath::SmoothStep(PS::ClutchChatterOutLo, DA::ClutchChatterHi, ClutchSmooth);
            const float RpmLoad = FMath::SmoothStep(PS::ClutchRpmLo, PS::ClutchRpmHi, Rpm) * (PS::ClutchLoadBase + PS::ClutchLoadSpan * FMath::Max(LoadSmooth, Thr));
            TargetClutchChatter = BandIn * BandOut * RpmLoad;
        }
        const float ChatterRate = (TargetClutchChatter > PowertrainDsp.ClutchChatterEnv) ? PS::ClutchAtkRateHz : PS::ClutchRelRateHz;
        PowertrainDsp.ClutchChatterEnv += ComputeRateEnvCoef(SubDt, ChatterRate) * (TargetClutchChatter - PowertrainDsp.ClutchChatterEnv);
        if (PowertrainDsp.ClutchChatterEnv < PS::WallSlapGainEps && TargetClutchChatter <= 0.f)
            PowertrainDsp.ClutchChatterEnv = 0.f;
    }

    // Physical sanity guard: even when bPhysicsGearbox is active, hard ECU rev-limiter cutting
    // can only engage near redline (never at low/mid RPM if a caller leaves bPhysicsLimiter stale).
    const float LimiterRefRedline = FMath::Min(
        (State.RedlineRpm > 1000.f) ? State.RedlineRpm : (EngProf.RevBaseRpm + EngProf.RevSpanRpm),
        EngProf.RevBaseRpm + EngProf.RevSpanRpm + 250.f);
    const bool bPhysicsLimNearRedline = State.bPhysicsLimiter && (Rpm >= LimiterRefRedline - 500.f);
    const bool bLimWant = State.bPhysicsGearbox ? bPhysicsLimNearRedline :
        (RawTach >= State.RedlineRpm - PS::LimiterRedlineMarginRpm && RawThrottle > PS::LimiterThrGate);
    if (bLimWant)
    {
        LimiterHoldSec = FMath::Min(LimiterHoldSec + SubDt, PS::LimiterHoldMaxSec);
        const float SustainedT = Unit((LimiterHoldSec - PS::LimiterSustStartSec) / PS::LimiterSustSpanSec);
        const float LimPopGain = FMath::Lerp(PS::LimiterPopGainLo, PS::LimiterPopGainHi, SustainedT);
        const float LimPopCooldown = EngProf.LimiterPopCooldownSec * FMath::Lerp(1.0f, PS::LimiterCooldownMaxMul, SustainedT);

        LimiterPhase += SubDt * (EngProf.LimiterBaseHz + EngProf.LimiterRevHz * Rev);
        if (LimiterPhase >= 1.f) LimiterPhase -= FMath::FloorToFloat(LimiterPhase);
        const bool bCut = LimiterPhase < EngProf.LimiterDutyCycle;
        if (!bCut && bLimiterCutting && PopCooldown <= 0.f && !bHasWave0Telemetry)
        {
            const bool bVoiceCapOk = (LimiterHoldSec <= PS::LimiterVoiceCapSec)
                || (OneShotPool.GetActiveCountForBus(EAudioBus::EgoPowertrain) < 3);
            if (bVoiceCapOk && Rng.NextUnit() < EngProf.LimiterPopRate)
            {
                TriggerEgoOneShot(EngProf.ExhaustPopGroup, PS::LimiterPopPitchBase + PS::LimiterPopPitchJitter * Rng.NextSigned(), LimPopGain, PS::LimiterPopPriority, true);
            }
            PopCooldown = LimPopCooldown;
        }
        bLimiterCutting = bCut;
    }
    else
    {
        LimiterPhase = 0.f;
        bLimiterCutting = false;
        LimiterHoldSec = FMath::Max(0.f, LimiterHoldSec - SubDt * PS::LimiterHoldDecayMul);
    }
    LimiterCut += SubFast * ((bLimiterCutting ? 1.f : 0.f) - LimiterCut);

    const EShiftPhase CurPhase = static_cast<EShiftPhase>(State.ShiftPhase);
    const EShiftPhase OldPhase = static_cast<EShiftPhase>(PrevShiftPhase);
    const float EdgeCut = State.bPhysicsGearbox ? RawCut : Cut;
    bool bTriggeredUpRelight = false;
    bool bTriggeredDownBlip = false;

    const bool bEnterUpshiftCut = (CurPhase == EShiftPhase::UpshiftCut && OldPhase != EShiftPhase::UpshiftCut)
        || (CurPhase == EShiftPhase::None && OldPhase == EShiftPhase::None && EdgeCut > PS::ShiftEdgeCutOn && !bCutEngaged);
    if (bEnterUpshiftCut)
    {
        bCutEngaged = true;
        TriggerMechTransient(0u, PS::ActuatorClickUpGain);
    }

    const bool bUpshiftRelightEdge = (OldPhase == EShiftPhase::UpshiftCut &&
            (CurPhase == EShiftPhase::UpshiftEngage || CurPhase == EShiftPhase::None))
        || (CurPhase == EShiftPhase::None && OldPhase == EShiftPhase::None && bCutEngaged && EdgeCut < PS::ShiftEdgeCutOff);
    if (bUpshiftRelightEdge)
    {
        bCutEngaged = false;
        bTriggeredUpRelight = true;
        TriggerMechTransient(1u, PS::DogLockUpGain);
        if (State.bPhysicsGearbox)
        {
            TriggerEgoOneShot(EngProf.UpshiftBarkGroup, PS::UpshiftBarkPitchBase + PS::UpshiftBarkPitchRev * Rev, PS::UpshiftBarkGain, PS::UpshiftBarkPriority, true);
            ++EgoUpshiftRelightTriggers;
        }
        else if (Thr > PS::LegacyBlipGate)
        {
            TriggerEgoOneShot(EngProf.ExhaustPopGroup, PS::LegacyUpPopPitchBase + PS::LegacyUpPopPitchJitter * Rng.NextSigned(), PS::LegacyUpPopGain, PS::LegacyUpPopPriority, true);
        }

        PowertrainDsp.TorqueBiteEnv = 1.0f;
        PowertrainDsp.MonocoqueExciteEnv = FMath::Max(PowertrainDsp.MonocoqueExciteEnv, PS::LashMonoNegScale);
        const float RpmGap = (State.ShaftRpm > 500.f) ? FMath::Abs(Rpm - State.ShaftRpm) : PS::ReboundFallbackGapRpm;
        PowertrainDsp.ReboundEnv = FMath::Clamp(RpmGap / PS::ReboundGapRefRpm, PS::ReboundMinAmp, 1.0f);
        PowertrainDsp.ReboundPhase = 0.f;

        if (EngProf.bTurbocharged && TurboBoost > PS::TurboShiftBoostGate && TurboFlutterCooldown <= 0.f)
        {
            PowertrainDsp.Waveguide.TurboUnit.TriggerSurge(TurboBoost * 0.85f, TurboBoost);
            TriggerEgoOneShot(EngProf.WastegateFlutterGroup, PS::TurboShiftPitchBase + PS::TurboShiftPitchSpan * TurboBoost,
                EngProf.TurboFlutterShiftGain * TurboBoost * 0.22f, PS::TurboShiftPriority, false);
            TurboFlutterCooldown = PS::TurboShiftCooldownSec;
        }
    }

    if (State.bPhysicsGearbox)
    {
        const bool bEnterDownBlip = (CurPhase == EShiftPhase::DownshiftBlip && OldPhase != EShiftPhase::DownshiftBlip)
            || (CurPhase == EShiftPhase::None && OldPhase == EShiftPhase::None && RawBlip > PS::ShiftEdgeBlipOn && !bBlipEngaged);
        if (bEnterDownBlip)
        {
            bBlipEngaged = true;
            bTriggeredDownBlip = true;
            TriggerMechTransient(0u, PS::ActuatorClickDnGain);
            TriggerEgoOneShot(EngProf.DownshiftBlipGroup, PS::DownBlipPitchBase + PS::DownBlipPitchRev * Rev, PS::DownBlipGain, PS::DownBlipPriority, true);
            ++EgoDownshiftBlipTriggers;
        }
        else if (CurPhase != EShiftPhase::DownshiftBlip && RawBlip < PS::ShiftEdgeBlipOff)
        {
            bBlipEngaged = false;
        }

        if (CurPhase == EShiftPhase::DownshiftSync && OldPhase != EShiftPhase::DownshiftSync)
        {
            TriggerMechTransient(1u, PS::DogLockDnGain);
            PowertrainDsp.ReboundEnv = FMath::Max(PowertrainDsp.ReboundEnv, PS::SnapRevSpan);
            PowertrainDsp.ReboundPhase = 0.f;
        }
    }

    if (State.ShiftEventCounter > LastShiftEventCounter)
    {
        if (!bTriggeredUpRelight && !bTriggeredDownBlip && OldPhase == EShiftPhase::None && CurPhase == EShiftPhase::None)
        {
            TriggerMechTransient(1u, PS::DogLockDnGain);
            TriggerEgoOneShot(EngProf.UpshiftBarkGroup, PS::UpshiftBarkPitchBase + PS::UpshiftBarkPitchRev * Rev, PS::PartOffScale, PS::DownBlipPriority, true);
            ++EgoUpshiftRelightTriggers;
            PowertrainDsp.TorqueBiteEnv = FMath::Max(PowertrainDsp.TorqueBiteEnv, PS::LegacyOverrunDrvScale);
            PowertrainDsp.ReboundEnv = FMath::Max(PowertrainDsp.ReboundEnv, 0.5f);
            PowertrainDsp.ReboundPhase = 0.f;
        }
        LastShiftEventCounter = State.ShiftEventCounter;
    }
    PrevShiftPhase = State.ShiftPhase;

    PowertrainDsp.TorqueBiteEnv *= FMath::Exp(-SubDt / PA::TorqueBiteDecayTauSec);
    PowertrainDsp.ReboundEnv *= FMath::Exp(-SubDt / PA::ReboundFallbackDecayTauSec);
    const float RawTwistVel = FMath::IsFinite(State.DrivelineTwistVelRadS) ? State.DrivelineTwistVelRadS : 0.f;
    const float TwistSmoothCoef = ComputeTauEnvCoef(SubDt, PA::TwistVelSmoothTauSec);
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
    else if (PowertrainDsp.ReboundEnv > PS::WallSlapGainEps)
    {
        PowertrainDsp.ReboundPhase += SubDt * EngProf.ReboundHz;
        if (PowertrainDsp.ReboundPhase >= 1.f) PowertrainDsp.ReboundPhase -= FMath::FloorToFloat(PowertrainDsp.ReboundPhase);
        ReboundWave = FMath::Sin(2.f * UE_PI * PowertrainDsp.ReboundPhase) * PowertrainDsp.ReboundEnv;
    }
    const float ReboundGainMul = 1.f + PA::ReboundMaxGainMod * ReboundWave;
    const double ReboundPitchMul = 1.0 + double(PA::ReboundMaxPitchMod) * double(ReboundWave);
    const float TorqueBiteMul = 1.f + PA::TorqueBiteMaxBoost * PowertrainDsp.TorqueBiteEnv;

    const bool bTcInputActive = (State.bTcIgnitionCutPulse != 0u) || (State.TcDriveCut > PS::DriveZoneOffset);
    if (State.bTcIgnitionCutPulse != 0u)
    {
        PowertrainDsp.TcPulseHoldS = EngProf.TcCutPeriodSec * PS::TcPulseHoldMul;
    }
    else
    {
        PowertrainDsp.TcPulseHoldS = FMath::Max(0.f, PowertrainDsp.TcPulseHoldS - SubDt);
    }
    if (bTcInputActive || PowertrainDsp.TcPulseHoldS > 0.f)
    {
        PowertrainDsp.TcStutterPhase += SubDt / FMath::Max(EngProf.TcCutPeriodSec, PS::TcMinPeriodSec);
        if (PowertrainDsp.TcStutterPhase >= 1.f)
            PowertrainDsp.TcStutterPhase -= FMath::FloorToFloat(PowertrainDsp.TcStutterPhase);
        const bool bTcCutNow = (PowertrainDsp.TcStutterPhase < PA::TcDutyCycle);
        if (!bTcCutNow && PowertrainDsp.bTcCutting)
        {
            PowertrainDsp.TcPopEnv = 1.0f;
        }
        PowertrainDsp.bTcCutting = bTcCutNow;
        const float TcTarget = bTcCutNow ? FMath::Clamp(FMath::Max(State.TcDriveCut, PS::TcMinDriveCut), PS::TcTargetLo, 1.f) : 0.f;
        PowertrainDsp.TcCutEnv += ComputeTauEnvCoef(SubDt, PA::TcCutAttackTauSec) * (TcTarget - PowertrainDsp.TcCutEnv);
    }
    else
    {
        PowertrainDsp.TcStutterPhase = 0.f;
        PowertrainDsp.bTcCutting = false;
        PowertrainDsp.TcCutEnv *= FMath::Exp(-SubDt / PA::TcCutReleaseTauSec);
    }
    PowertrainDsp.TcPopEnv *= FMath::Exp(-SubDt / PA::TcPopDecayTauSec);
    const float TcCutMul = 1.f - FMath::Clamp(PowertrainDsp.TcCutEnv * PA::TcCutMaxDepth, 0.f, PA::TcCutMaxClamp);

    PopCooldown = FMath::Max(0.f, PopCooldown - SubDt);
    if (!bHasWave0Telemetry && State.Gear > 0 && Overrun > PS::LegacyPopOverrunGate && Thr < PS::LegacyPopThrGate && Cut < PS::LegacyPopCutGate && PopCooldown <= 0.f)
    {
        const float Prob = (PS::LegacyPopBaseProb + PS::LegacyPopOverrunProb * Overrun + Lift) * EngProf.ExhaustPopProbScale * SubDt;
        if (Rng.NextUnit() < Prob)
        {
            const float PopParity = FMath::Clamp(EngProf.EgoFormantMakeupGain * PS::TcPulseHoldMul, PS::SnapRevBase, 1.0f);
            TriggerEgoOneShot(EngProf.ExhaustPopGroup, PS::LegacyPopPitchBase + PS::LegacyPopPitchRev * Rev + PS::LegacyPopPitchJitter * Rng.NextSigned(),
                (PS::LegacyPopGainBase + PS::LegacyPopGainSpan * Overrun) * PopParity, 0.5f, true);
            PopCooldown = PS::LegacyPopCooldownBase + PS::LegacyPopCooldownSpan * FMath::Abs(Rng.NextSigned());
        }
    }
    Lift *= FMath::Max(0.f, 1.f - PS::LiftDecayRate * SubDt);

    const PA::FThermalCrackleSpec CrackSpec = PA::GetThermalCrackleSpec(State.Profile);
    const float HotHeatFrac = (PowertrainDsp.ExhaustHeatSmooth >= 0.f)
        ? Unit((PowertrainDsp.ExhaustHeatSmooth - PA::ExhaustHeatHotLower) / (PA::ExhaustHeatHotFull - PA::ExhaustHeatHotLower))
        : 0.f;
    const float ColdVacuumFrac = (PowertrainDsp.ExhaustHeatSmooth >= 0.f)
        ? Unit((PA::ExhaustHeatColdUpper - PowertrainDsp.ExhaustHeatSmooth) / PA::ExhaustHeatColdUpper)
        : 0.f;
    if (HotHeatFrac > 0.02f && Overrun > PA::OverrunCrackleMinOverrun && FastThrottle < PA::OverrunCrackleMaxThrottle && Cut < PS::LegacyPopCutGate)
    {
        const float CrackleRateHz = FMath::Lerp(PA::OverrunCrackleBaseRateHz, PA::OverrunCracklePeakRateHz, HotHeatFrac)
            * CrackSpec.RateScale * (PS::SnapRevSpan + PS::SnapRevBase * Overrun) * (0.5f + 0.5f * Rev);
        if (PowertrainDsp.RoughRng.NextUnit() < FMath::Clamp(CrackleRateHz * SubDt, 0.f, PS::CrackleMaxProb))
        {
            const float PulseAmp = (PS::SnapRevBase + PS::SnapRevSpan * PowertrainDsp.RoughRng.NextUnit()) * HotHeatFrac * Overrun;
            // Audio 3.0 Wave 3.0B Pillar 6: Inject hot-pipe overrun micro-detonations directly into the exhaust waveguide!
            PowertrainDsp.Waveguide.TriggerThermalCrackle(PulseAmp * CrackSpec.GainScale * 1.45f,
                PowertrainDsp.ExhaustHeatSmooth >= 0.f ? PowertrainDsp.ExhaustHeatSmooth : 0.75f);
            PowertrainDsp.ThermalCrackleEnv = FMath::Max(PowertrainDsp.ThermalCrackleEnv, PulseAmp * 0.35f);
            PowertrainDsp.ThermalCrackleSubEnv = FMath::Max(PowertrainDsp.ThermalCrackleSubEnv, PulseAmp * PS::CrackleSubEnvScale * 0.35f);
        }
    }
    PowertrainDsp.ThermalCrackleEnv *= FMath::Exp(-SubDt / PA::OverrunCracklePulseDecayS);
    PowertrainDsp.ThermalCrackleSubEnv *= FMath::Exp(-SubDt / (PA::OverrunCracklePulseDecayS * PS::CrackleSubDecayMul));
    if (PowertrainDsp.ThermalCrackleEnv < PS::CrackleActiveEps) PowertrainDsp.ThermalCrackleEnv = 0.f;
    if (PowertrainDsp.ThermalCrackleSubEnv < PS::CrackleActiveEps) PowertrainDsp.ThermalCrackleSubEnv = 0.f;

    const float FiringHz = FMath::Clamp(Rpm * EngProf.PrimaryFiringOrder / PA::SecondsPerMinute, PS::FiringMinHz, PS::FiringMaxHz);
    const float CtrlRate = Rate / PA::ControlRateSubDiv;
    const float RoughCoef = ComputeOnePoleLpCoef(CtrlRate, FiringHz);
    const float ImepCoef = ComputeOnePoleLpCoef(CtrlRate, PS::ImepBaseHz + PS::ImepRevHz * Rev);
    const double PitchJitter = 1.0 + double(EngProf.RoughnessPitchDepth * PowertrainDsp.ImepLp);

    const float AccelBloom = Unit(FMath::Max(RpmRateSmooth, 0.f) / PS::AccelBloomRefRpmS) * PS::AccelBloomScale;
    const float EffectiveLoad = Unit(LoadSmooth + AccelBloom);

    const float IdleFloor = EngProf.IdleFloorBase + EngProf.IdleFloorRise * FMath::SmoothStep(EngProf.MinRpm, PS::IdleSmoothHiRpm, Rpm);
    const float RpmBuild = EngProf.RpmBuildBase + EngProf.RpmBuildScale * FMath::Pow(Rev, EngProf.RpmBuildExp);
    const float LoadBoost = EngProf.LoadBoostBase + EngProf.LoadBoostScale * LoadSmooth;
    const float SustainedLimRelief = FMath::Lerp(1.0f, PS::SustainedLimReliefLo, Unit((LimiterHoldSec - PS::LimiterSustStartSec) / PS::LimiterSustSpanSec));
    const float CutMul = (1.f - EngProf.ShiftCutDepth * Cut)
        * (1.f - EngProf.LimiterCutDepth * SustainedLimRelief * LimiterCut)
        * TcCutMul;
    const float IntakeCutMul = (1.f - EngProf.ShiftCutDepth * Cut)
        * (1.f - EngProf.LimiterCutDepth * PS::IntakeLimCutScale * LimiterCut);
    const float EngGain = (IdleFloor + RpmBuild * LoadBoost) * TorqueBiteMul * ReboundGainMul
        * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;

    const bool bUseGearbox = (State.Gear > 0 && State.SpeedKph > PA::GearboxMinSpeedKph);
    float GbCoastBright = 0.f;
    float ActiveGearRatio = 1.48f;
    const double MechPitchMod = 1.0 + double(PS::MechJitterScale) * (PitchJitter - 1.0);
    if (bUseGearbox)
    {
        const float SpeedNorm = Unit(State.SpeedKph / PA::GearboxRefSpeedKph);
        const int32 GearIdx = FMath::Clamp(State.Gear - 1, 0, 5);
        ActiveGearRatio = FMath::Max(EngProf.GearRatios[GearIdx], 0.5f);
        const float FinalPitch = FMath::Clamp(
            EngProf.GearboxFinalBasePitch + EngProf.GearboxFinalSpeedSlope * SpeedNorm,
            PA::GearboxPitchMin, PA::GearboxPitchMax);
        const float ToothFactor = FMath::Pow(ActiveGearRatio / PS::GbToothRefRatio, PS::GbToothExp) * PA::GearMeshPitchBias[GearIdx];
        const float CoastFlankShift = FMath::Lerp(1.f, PA::GearCoastFlankShiftHz[GearIdx], Overrun);
        const float InputPitch = FMath::Clamp(
            (EngProf.GearboxInputBasePitch + EngProf.GearboxInputRpmSlope * (Rpm / PS::GbInputRpmRef) * ToothFactor) * CoastFlankShift,
            PS::GbInputMinPitch, PA::GearboxPitchMax);
        PowertrainDsp.LastGbFinalPitch = FinalPitch;
        PowertrainDsp.LastGbInputPitch = InputPitch;
        GbCoastBright = EngProf.GearboxCoastBrightness * Overrun * PA::GearboxCoastBrightScale;
    }
    else
    {
        PowertrainDsp.LastGbFinalPitch = 0.f;
        PowertrainDsp.LastGbInputPitch = 0.f;
    }

    float TurboGain = 0.f;
    float TurboAirOutGain = 0.f;
    float TurboPitchMul = 1.f;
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
            const float ThrDemand = PS::TurboThrBase + PS::TurboThrSpan * FMath::Max(Thr, PS::TurboBlipScale * Blip);
            TargetBoost = Unit(ExhaustFlow * ThrDemand * (1.f - PS::TurboCutScale * Cut));
        }
        const float Tau = (TargetBoost >= TurboBoost) ? EngProf.TurboSpoolTauSec : EngProf.TurboDumpTauSec;
        const float BoostAlpha = ComputeTauEnvCoef(SubDt, FMath::Max(Tau, PS::SnapMinDecaySec));
        PrevTurboBoost = TurboBoost;
        TurboBoost += BoostAlpha * (TargetBoost - TurboBoost);

        const float BoostDropDelta = FMath::Max(0.f, PrevTurboBoost - TurboBoost);
        const float BoostDropRate = BoostDropDelta / FMath::Max(SubDt, 1e-4f);
        BoostDumpIntegral = BoostDumpIntegral * FMath::Exp(-SubDt / PS::TurboDumpIntTauSec) + BoostDropDelta;

        TurboFlutterCooldown = FMath::Max(0.f, TurboFlutterCooldown - SubDt);
        if (FastThrottle < PS::TurboDumpThrGate && PrevTurboBoost > PS::TurboDumpBoostGate && TurboFlutterCooldown <= 0.f
            && (BoostDropRate > PS::TurboDumpRateThresh || BoostDumpIntegral > PS::TurboDumpIntThresh))
        {
            const float DumpStrength = FMath::Max(BoostDumpIntegral, BoostDropRate * PS::TurboDumpRateWeight);
            const float DumpScale = FMath::Clamp(0.24f + 0.76f * FMath::SmoothStep(0.08f, 0.65f, DumpStrength), PS::GbClutchFloor, 1.0f);
            const float BoostGate = FMath::SmoothStep(PS::DriveClutchOffset, PS::LashMonoPosScale, PrevTurboBoost);
            // Audio 3.0 Wave 3.0B Pillar 6: Waveguide-native compressor surge chopper (primary visceral flutter)
            // + subtle -14 dB mechanical BOV valve click preserving OneShotPool G2d monotonic telemetry.
            PowertrainDsp.Waveguide.TurboUnit.TriggerSurge(DumpScale * BoostGate * 1.15f, PrevTurboBoost);
            const float FlutterPitch = PS::TurboFlutterPitchBase + PS::TurboFlutterPitchSpan * PrevTurboBoost + PS::DriveZoneOffset * Rng.NextSigned();
            const float FlutterGain = EngProf.TurboFlutterGain * DumpScale * BoostGate * 0.22f;
            TriggerEgoOneShot(EngProf.WastegateFlutterGroup, FlutterPitch, FlutterGain, PS::BfZoneHoodScale, false);
            TurboFlutterCooldown = PS::TurboFlutterCooldownSec;
            BoostDumpIntegral = 0.f;
        }

        if (TurboBoost > 0.03f)
        {
            TurboPitchMul = float(MechPitchMod);
            const float TurboPersp = Unit(Persp.IntakeBalance);
            const float BoostEnv = FMath::SmoothStep(0.08f, PS::LashMonoNegScale, TurboBoost)
                * (PA::OverrunHollowMixScale + PS::BloomOverrunCut * LoadSmooth)
                * (1.f + EngProf.TurboHoodBoost * TurboPersp);
            // Keep Chase twin-turbo spool grounded & exhaust-dominated (stronger behind-ear lift in Hood/Onboard!)
            const float ChaseSpoolTrim = FMath::Lerp(0.78f, 1.12f, TurboPersp);
            TurboGain = BoostEnv * EngProf.TurboSpoolGain * ChaseSpoolTrim;
            TurboAirOutGain = BoostEnv * EngProf.TurboAirGain * ChaseSpoolTrim;
        }
    }
    else
    {
        TurboBoost = 0.f;
        PrevTurboBoost = 0.f;
        BoostDumpIntegral = 0.f;
    }

    const float TargetExhaustLpHz = FMath::Max(PS::ExhaustLpMinHz, EngProf.ExhaustLpBaseHz - TurboBoost * EngProf.ExhaustLpBoostDropHz);
    if (FMath::Abs(TargetExhaustLpHz - PowertrainDsp.LastExhaustLpHz) > PA::ExhaustLpRetuneDeltaHz)
    {
        PowertrainDsp.ExhaustLp.SetLowPass(Rate, TargetExhaustLpHz, EngProf.ExhaustLpQ);
        PowertrainDsp.LastExhaustLpHz = TargetExhaustLpHz;
    }

    const float ThroatOpenCurve = FMath::Pow(Unit(LoadSmooth * FMath::Lerp(PS::ThroatClutchFloor, 1.0f, ClutchSmooth)), PS::ThroatOpenExp);
    const float TargetThroatHz = FMath::Lerp(
        EngProf.ThroatClosedHz * (1.f - PS::ThroatOverrunCut * Overrun),
        EngProf.ThroatOpenHz,
        ThroatOpenCurve);
    if (FMath::Abs(TargetThroatHz - PowertrainDsp.LastThroatHz) > PA::ThroatLpRetuneDeltaHz)
    {
        if (TargetThroatHz >= PA::ThroatLpBypassHz)
            PowertrainDsp.ThroatLp.SetBypass();
        else
            PowertrainDsp.ThroatLp.SetLowPass(Rate, TargetThroatHz, PS::ThroatLpQ);
        PowertrainDsp.LastThroatHz = TargetThroatHz;
    }

    // Audio 4.0 Wave 4.0A: 6-camera physical perspective weights (Legacy mirrors State.Hood/State.Far bit-identically).
    const float HoodAmt      = Unit(Persp.Enclosure);
    const float ConductAmt   = Unit(Persp.StructureConduction);
    const float IntakeAmt    = Unit(Persp.IntakeBalance);
    const float RearAttenAmt = Unit(Persp.ExhaustRearAtten);
    const float FarAmt       = Unit(Persp.ExteriorDist);
    const float TargetCabinResDb = EngProf.CabinResDb * HoodAmt;
    if (FMath::Abs(TargetCabinResDb - PowertrainDsp.LastCabinResDb) > PA::CabinResRetuneDeltaDb)
    {
        PowertrainDsp.CabinRes.SetPeaking(Rate, EngProf.CabinResHz, EngProf.CabinResQ, TargetCabinResDb);
        PowertrainDsp.LastCabinResDb = TargetCabinResDb;
    }

    const float ExhaustRearScale = (1.f - EngProf.RearExhaustHoodAtten * RearAttenAmt)
        * ((State.Profile == EVehicleProfile::GT3_V10) ? FMath::Lerp(1.0f, 0.86f, RearAttenAmt) : 1.0f);
    const float CabinBlend = EngProf.CabinLpWet * HoodAmt;
    const float HoodOutScale = FMath::Lerp(1.f, EngProf.HoodMakeupGain, HoodAmt);
    const float FarRoll = 1.f - PS::FarRollAtten * FarAmt;

    // Audio 2.1 Pillar B: 3-Point Separated Vehicle Acoustic Radiation + Continuous Camera-Yaw Spatialization
    // (Node A: Intake/Turbo, Node B: Monocoque/Gearbox/Mech -> 256-tap IR, Node C: Physical Exhaust Tip Layout).
    const float CamYaw = FMath::IsFinite(State.CameraYawRelRad) ? State.CameraYawRelRad : 0.f;
    const float CosYaw = FMath::Cos(CamYaw);
    const float SinYaw = FMath::Sin(CamYaw);
    const float LookBackAmt = Unit(0.5f * (1.f - CosYaw));
    const float SideOrbitAmt = FMath::Abs(SinYaw);

    float IntakeYawScale = 1.f;
    if (EngProf.IntakeLayout == EVehicleIntakeLayout::Front)
    {
        IntakeYawScale = 1.f + 0.22f * LookBackAmt + 0.14f * SideOrbitAmt;
    }
    else
    {
        IntakeYawScale = 1.f + 0.16f * SideOrbitAmt + 0.08f * LookBackAmt;
    }
    const float HoodIntakeGain = (State.Profile == EVehicleProfile::GT3_Flat6) ? 1.85f
        : ((State.Profile == EVehicleProfile::GT3_V10) ? 1.75f
        : ((State.Profile == EVehicleProfile::GT3_V8_AMG) ? 1.10f
        : ((State.Profile == EVehicleProfile::GT3_TurboV8_McLaren720S) ? 1.55f : 1.25f)));
    const float IntakePerspScale = FMath::Lerp(0.62f, HoodIntakeGain, IntakeAmt) * IntakeYawScale;
    const float GbHoodLift = (State.Profile == EVehicleProfile::GT3_Flat6) ? FMath::Lerp(1.0f, 2.20f, ConductAmt)
        : ((State.Profile == EVehicleProfile::GT3_V10) ? FMath::Lerp(1.0f, 1.55f, ConductAmt) : 1.0f);
    // Crisp high-frequency ITB / front-hood airbox induction radiation routed to Node A (post-FIR) on mounted views:
    const bool bUseHoodInductionNodeA = (IntakeAmt > PS::SnapActiveEps)
        && (State.Profile == EVehicleProfile::GT3_V10
            || State.Profile == EVehicleProfile::GT3_Flat6
            || State.Profile == EVehicleProfile::GT3_TurboV8_McLaren720S
            || State.Profile == EVehicleProfile::GT3_V8_AMG);
    const float HoodIndNodeAScale = (State.Profile == EVehicleProfile::GT3_TurboV8_McLaren720S) ? 0.96f
        : ((State.Profile == EVehicleProfile::GT3_V10) ? 1.16f
        : ((State.Profile == EVehicleProfile::GT3_V8_AMG) ? 0.94f : 1.0f));
    const float NaItbHoodGain = bUseHoodInductionNodeA
        ? (EngProf.IntakeLoadBoost * HoodIndNodeAScale * IntakeAmt * (0.28f + 0.72f * LoadSmooth) * IntakeYawScale * IntakeCutMul)
        : 0.f;

    float ExhaustYawScale = 1.f;
    float ExhaustRightHfBias = 0.f; // > 450 Hz subtle lateral bias for single right-fender exhaust (M4)
    if (EngProf.ExhaustLayout == EVehicleExhaustLayout::BilateralSide)
    {
        // AMG GT3 Evo bilateral rocker sill exits: blooms on side-orbit and open Hood!
        ExhaustYawScale = 1.f + 0.18f * SideOrbitAmt - 0.12f * LookBackAmt;
    }
    else if (EngProf.ExhaustLayout == EVehicleExhaustLayout::RightFrontFender)
    {
        // BMW M4 GT3 single right front-fender exit: slight right HF presence rotating with camera yaw.
        ExhaustYawScale = 1.f + 0.12f * SideOrbitAmt + 0.06f * FMath::Max(SinYaw, 0.f);
        ExhaustRightHfBias = 0.18f * CosYaw * (1.f - 0.35f * FarAmt);
    }
    else
    {
        // Huracan / 992 / 720S rear twin exits: max behind car, smoothly rolls off on Look-Back.
        ExhaustYawScale = 1.f - 0.26f * LookBackAmt - 0.06f * SideOrbitAmt;
    }
    const float LookBackHfCoef = (LookBackAmt > 0.08f && EngProf.ExhaustLayout == EVehicleExhaustLayout::RearTwin)
        ? ComputeOnePoleLpCoef(Rate, FMath::Lerp(9500.f, 2600.f, LookBackAmt)) : 1.f;
    const bool bApplyLookBackLp = (LookBackAmt > 0.08f && EngProf.ExhaustLayout == EVehicleExhaustLayout::RearTwin);
    const float FenderHpCoef = (FMath::Abs(ExhaustRightHfBias) > 0.01f) ? ComputeOnePoleLpCoef(Rate, 460.f) : 0.f;

    float PreExhL[SubBlockMax] = {};
    float PreExhR[SubBlockMax] = {};
    const bool bHasPreExh = OneShotPool.HasActivePreFilterEgo();
    if (bHasPreExh)
    {
        OneShotPool.RenderEgoExhaustPreFilterSubBlock(PreExhL, PreExhR, Count);
    }
    const float PreExhMakeup = FMath::Clamp(EngProf.EgoFormantMakeupGain, PS::PreExhMakeupMin, PS::PreExhMakeupMax);

    bool bHasMech = false;
    for (int32 M = 0; M < FPowertrainDsp::MaxMechSlots; ++M)
    {
        if (PowertrainDsp.MechSlots[M].bActive) { bHasMech = true; break; }
    }
    const float MechPerspGain = FMath::Lerp(PA::MechChaseGain, PA::MechHoodGain, ConductAmt) * (1.f - PA::MechFarAtten * FarAmt);

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    float EgoZoneRevBoost = 0.f;
    if (State.bHasMultiZoneWeights != 0u)
    {
        const float WallProx = (State.WallDistanceM < State.WallMaxDistM)
            ? Unit(1.f - State.WallDistanceM / FMath::Max(State.WallMaxDistM, 1.f)) : 0.f;
        const float HoodZoneAtten = FMath::Lerp(1.0f, PS::EgoZoneHoodAtten, HoodAmt);
        const float GsBoost  = State.ZoneGrandstandWeight * PS::EgoZoneGrandstandRev * HoodZoneAtten;
        const float ForBoost = State.ZoneForestWeight * PS::EgoZoneForestRev * FMath::Lerp(1.0f, PS::ShiftEdgeCutOn, HoodAmt);
        const float WallBoost = FMath::Max(State.ZoneWallWeight * PS::EgoZoneWallRev, WallProx * PS::EgoZoneOpenWallRev) * State.WallReflScale * HoodZoneAtten;
        EgoZoneRevBoost = FMath::Clamp(FMath::Max3(GsBoost, ForBoost, WallBoost) + 0.25f * FMath::Min(GsBoost, WallBoost), 0.f, 0.32f);
    }
    else if (State.SpatialZone == ESpatialZoneKind::Grandstand)
    {
        EgoZoneRevBoost = PS::EgoZoneGrandstandRev * FMath::Lerp(1.0f, PS::EgoZoneHoodAtten, HoodAmt);
    }
    else if (State.SpatialZone == ESpatialZoneKind::ForestCorridor)
    {
        EgoZoneRevBoost = PS::EgoZoneForestRev * FMath::Lerp(1.0f, PS::ShiftEdgeCutOn, HoodAmt);
    }
    else if (State.SpatialZone == ESpatialZoneKind::ConcreteWall || State.SpatialZone == ESpatialZoneKind::ArmcoBarrier)
    {
        const float Prox = Unit(1.f - State.WallDistanceM / FMath::Max(State.WallMaxDistM, 1.f));
        EgoZoneRevBoost = Prox * PS::EgoZoneWallRev * State.WallReflScale * FMath::Lerp(1.0f, PS::EgoZoneHoodAtten, HoodAmt);
    }
    else if (State.WallDistanceM < State.WallMaxDistM)
    {
        const float Prox = Unit(1.f - State.WallDistanceM / FMath::Max(State.WallMaxDistM, 1.f));
        EgoZoneRevBoost = Prox * PS::EgoZoneOpenWallRev * State.WallReflScale * FMath::Lerp(1.0f, PS::EgoZoneHoodAtten, HoodAmt);
    }
    EgoBus.ReverbSend = FMath::Clamp((GetReflectWet() + EgoZoneRevBoost) * FarRoll, 0.f, PS::EgoZoneRevMax);

    const bool bHasWaveBackfire = (PowertrainDsp.Waveguide.RelightSubEnv > 0.001f
        || PowertrainDsp.Waveguide.RelightCrackEnv > 0.001f
        || PowertrainDsp.Waveguide.WaveCrackleEnv > 0.001f
        || bTriggeredUpRelight || bTriggeredDownBlip);
    float BackfireSpatialSend = 0.f;
    if ((bHasPreExh || bHasWaveBackfire) && (State.bHasMultiZoneWeights != 0u || State.SpatialZone != ESpatialZoneKind::Open || State.WallDistanceM < State.WallMaxDistM || State.UnderpassReverbBoost > PS::WallSlapGainEps))
    {
        const float WallProx = (State.WallDistanceM < State.WallMaxDistM)
            ? Unit(1.f - State.WallDistanceM / FMath::Max(State.WallMaxDistM, 1.f)) : 0.f;
        float ZoneAmt = 0.f;
        if (State.bHasMultiZoneWeights != 0u)
        {
            ZoneAmt = FMath::Max3(
                FMath::Max(State.ZoneUnderpassWeight * PS::BfZoneUnderpass, State.UnderpassReverbBoost * PS::BfZoneUnderpassMul),
                State.ZoneGrandstandWeight * PS::BfZoneGrandstand,
                FMath::Max(State.ZoneForestWeight * PS::BfZoneForest, FMath::Max(State.ZoneWallWeight, WallProx) * PS::BfZoneWallScale * State.WallReflScale));
        }
        else
        {
            ZoneAmt = (State.SpatialZone == ESpatialZoneKind::UnderpassBridge) ? PS::BfZoneUnderpass
                : ((State.SpatialZone == ESpatialZoneKind::Grandstand) ? PS::BfZoneGrandstand
                : ((State.SpatialZone == ESpatialZoneKind::ForestCorridor) ? PS::BfZoneForest
                : FMath::Max(WallProx * PS::BfZoneWallScale * State.WallReflScale, State.UnderpassReverbBoost * PS::BfZoneUnderpassMul)));
        }
        BackfireSpatialSend = FMath::Clamp(ZoneAmt * FMath::Lerp(1.0f, PS::BfZoneHoodScale, HoodAmt), 0.f, PS::BfZoneMaxSend)
            * (EgoBus.bMuted ? 0.f : FMath::Max(EgoBus.Fader, 0.f));
    }
    float* RevSendBufL = (BackfireSpatialSend > PS::WallSlapGainEps) ? Mixer.GetReverbSendBufferL() : nullptr;
    float* RevSendBufR = (BackfireSpatialSend > PS::WallSlapGainEps) ? Mixer.GetReverbSendBufferR() : nullptr;
    const bool bUseThrottleSnap = (PowertrainDsp.ThrottleSnapEnv > PA::ActiveOrderEpsilon);
    const float ThrottleSnapOutGain = bUseThrottleSnap
        ? (PowertrainDsp.ThrottleSnapEnv * PA::ThrottleSnapMaxGain * SnapSpec.GainScale
            * FMath::Lerp(PS::SnapRevSpan, SnapSpec.HoodBias, IntakeAmt) * IntakeCutMul * EngProf.MasterEngineGain)
        : 0.f;
    const bool bUseThermalCrackle = (PowertrainDsp.ThermalCrackleEnv > PA::ActiveOrderEpsilon);
    const float ThermalCrackleOutGain = bUseThermalCrackle
        ? (PowertrainDsp.ThermalCrackleEnv * CrackSpec.GainScale * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain)
        : 0.f;
    const float ThermalCrackleSubPhaseStep = 2.f * UE_PI * CrackSpec.SubPulseHz * Dt;

    const bool bUseHood = (HoodAmt > PS::SnapActiveEps);
    const bool bUseTurboWave = EngProf.bTurbocharged && ((TurboGain > PS::SnapActiveEps) || (PowertrainDsp.Waveguide.GetTurboSurgeEnv() > 0.002f));
    const bool bUseOverrunFx = (Overrun > 0.02f);
    const float OverrunHollowMix = Overrun * PA::OverrunHollowMixScale * (PS::SnapRevBase + PS::SnapRevSpan * Rev);
    const float OverrunBurbleLevel = Overrun * EngProf.OverrunBurbleGain * (PS::SnapRevBase + PS::SnapRevSpan * Rev + PS::SnapBaseAmp * Lift) * EngGain * (CutMul * CutMul);
    const float BurbleLpCoef = ComputeOnePoleLpCoef(CtrlRate, PA::OverrunBurbleLpHz);
    const float TcPopLevel = PowertrainDsp.TcPopEnv * PA::TcPopOutGain * 0.35f * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;

    const double CrankInc720 = 0.5 * (double(Rpm) / 60.0) * double(Dt) * PitchJitter * ReboundPitchMul;
    const uint32 PrimaryMult = uint32(FMath::Max(1, FMath::RoundToInt(EngProf.PrimaryFiringOrder * 2.f)));
    const uint32 SubMult = FMath::Max(1u, PrimaryMult >> 1);
    const uint32 PhaseStart32 = uint32(PowertrainDsp.CrankPhase720 * 4294967296.0);
    const uint32 PhaseStep32 = uint32(CrankInc720 * 4294967296.0 + 0.5);
    uint32 SubPhase32 = PhaseStart32 * SubMult;
    const uint32 SubStep32 = PhaseStep32 * SubMult;
    const float* RESTRICT LutTable = GSineLut2048.Table;

    // Item 555 Clean Fusion: Render per-cylinder crank-angle combustion + dual-bank thermal waveguide
    // + coherent mono collector (<350 Hz) + 3-band 2x-OS half-band exhaust saturation + physical intake/gearbox.
    FCombustionSubBlockParams WaveParams;
    WaveParams.SampleRate = Rate;
    WaveParams.Rpm = Rpm;
    WaveParams.IdleRpm = EngProf.RevBaseRpm;
    WaveParams.RedlineRpm = EngProf.RevBaseRpm + EngProf.RevSpanRpm;
    WaveParams.Throttle = FastThrottle;
    WaveParams.Load = EffectiveLoad;
    WaveParams.Overrun = Overrun;
    WaveParams.CoastZone = CoastZone;
    WaveParams.Clutch = ClutchSmooth;
    WaveParams.ExhaustHeat = (PowertrainDsp.ExhaustHeatSmooth >= 0.f) ? PowertrainDsp.ExhaustHeatSmooth : 0.65f;
    WaveParams.CutMul = CutMul;
    WaveParams.ShiftCutFrac = Unit(EngProf.ShiftCutDepth * Cut);
    WaveParams.TcCutFrac = Unit(PowertrainDsp.TcCutEnv * PA::TcCutMaxDepth);
    WaveParams.LimiterCutFrac = Unit(EngProf.LimiterCutDepth * SustainedLimRelief * LimiterCut);
    WaveParams.bTcActive = PowertrainDsp.bTcCutting;
    WaveParams.bLimiterActive = bLimWant || (LimiterCut > 0.05f);
    WaveParams.IntakeCutMul = IntakeCutMul;
    WaveParams.ReboundGainMul = ReboundGainMul;
    WaveParams.TorqueBiteMul = TorqueBiteMul;
    WaveParams.PitchJitterMul = float(PitchJitter * ReboundPitchMul);
    WaveParams.TurboBoost = TurboBoost;
    WaveParams.SpeedKph = State.SpeedKph;
    WaveParams.Gear = State.Gear;
    WaveParams.GearRatio = ActiveGearRatio;
    WaveParams.HoodAmt = ConductAmt;
    const int32 ActiveGearIdx = FMath::Clamp(State.Gear - 1, 0, 5);
    WaveParams.GearboxGainScale = EngProf.GearboxGainScale;
    WaveParams.GearboxHoodBoost = EngProf.GearboxHoodBoost;
    WaveParams.GearboxCoastBright = GbCoastBright;
    WaveParams.SignedDrivelineTorqueNorm = SignedDrvSmooth;
    WaveParams.DrivelineTwistVelRadS = PowertrainDsp.TwistVelSmooth;
    WaveParams.LsdLockTorqueNorm = State.LsdLockTorqueNorm;
    WaveParams.GearOilChurnDamp = PA::GearOilChurnDamp[ActiveGearIdx];
    WaveParams.GearboxTwistLoadMod = PA::GearboxTwistLoadModMax * Unit(FMath::Abs(PowertrainDsp.TwistVelSmooth) / PA::TwistVelFullScaleRadS);
    WaveParams.bTriggerUpshiftBang = bTriggeredUpRelight;
    WaveParams.bTriggerDownshiftBlip = bTriggeredDownBlip;

    float WaveExhL[SubBlockMax];
    float WaveExhR[SubBlockMax];
    float WaveInL[SubBlockMax];
    float WaveInR[SubBlockMax];
    float WaveGbL[SubBlockMax];
    float WaveGbR[SubBlockMax];
    float WaveBfTapL[SubBlockMax] = {};
    float WaveBfTapR[SubBlockMax] = {};
    const bool bWantBfTap = (RevSendBufL != nullptr && RevSendBufR != nullptr);
    PowertrainDsp.Waveguide.RenderEgoSubBlock(
        State.Profile, WaveParams,
        WaveExhL, WaveExhR, WaveInL, WaveInR, WaveGbL, WaveGbR, Count,
        bWantBfTap ? WaveBfTapL : nullptr,
        bWantBfTap ? WaveBfTapR : nullptr,
        &PowertrainDsp.EgoPrimarySimd);

    // Audio 3.0 Wave 3.0B Pillar 6: Waveguide-native twin-turbo compressor spool + charge-pipe rush + surge flutter.
    float WaveTurboL[SubBlockMax];
    float WaveTurboR[SubBlockMax];
    if (bUseTurboWave)
    {
        PowertrainDsp.Waveguide.TurboUnit.RenderEgoStereo(
            State.Profile, Rate, Rev, TurboBoost, LoadSmooth,
            TurboGain * IntakeYawScale, TurboAirOutGain * IntakeYawScale,
            EngProf.TurboFlutterGain * IntakeYawScale, TurboPitchMul,
            PowertrainDsp.RoughRng, WaveTurboL, WaveTurboR, Count);
    }

    const bool bUseThroatLp = (PowertrainDsp.LastThroatHz < PA::ThroatLpBypassHz);
    const bool bUseTcPop = (TcPopLevel > PS::SnapActiveEps);
    float MechBreath = 1.f + PS::MechBreathImep * PowertrainDsp.ImepLp + PS::MechBreathRough * PowertrainDsp.RoughLp2;

    float NodeBodyExhL[SubBlockMax];
    float NodeBodyExhR[SubBlockMax];
    float NodeIntakeL[SubBlockMax];
    float NodeIntakeR[SubBlockMax];

    // Audio 3.0 Wave 3.0A Pillar 1: Hoist Formants[0..2] + ExhaustLp stereo biquad coeffs & states
    // into local registers inside a single fused loop (zero intermediate buffer traffic, bit-identical RNG order).
    const bool bF0On = !PowertrainDsp.Formants[0].bBypass;
    const float F0B0 = PowertrainDsp.Formants[0].B0, F0B1 = PowertrainDsp.Formants[0].B1, F0B2 = PowertrainDsp.Formants[0].B2,
                F0A1 = PowertrainDsp.Formants[0].A1, F0A2 = PowertrainDsp.Formants[0].A2;
    float F0Z1L = PowertrainDsp.Formants[0].Z1L, F0Z2L = PowertrainDsp.Formants[0].Z2L,
          F0Z1R = PowertrainDsp.Formants[0].Z1R, F0Z2R = PowertrainDsp.Formants[0].Z2R;
    const bool bF1On = !PowertrainDsp.Formants[1].bBypass;
    const float F1B0 = PowertrainDsp.Formants[1].B0, F1B1 = PowertrainDsp.Formants[1].B1, F1B2 = PowertrainDsp.Formants[1].B2,
                F1A1 = PowertrainDsp.Formants[1].A1, F1A2 = PowertrainDsp.Formants[1].A2;
    float F1Z1L = PowertrainDsp.Formants[1].Z1L, F1Z2L = PowertrainDsp.Formants[1].Z2L,
          F1Z1R = PowertrainDsp.Formants[1].Z1R, F1Z2R = PowertrainDsp.Formants[1].Z2R;
    const bool bF2On = !PowertrainDsp.Formants[2].bBypass;
    const float F2B0 = PowertrainDsp.Formants[2].B0, F2B1 = PowertrainDsp.Formants[2].B1, F2B2 = PowertrainDsp.Formants[2].B2,
                F2A1 = PowertrainDsp.Formants[2].A1, F2A2 = PowertrainDsp.Formants[2].A2;
    float F2Z1L = PowertrainDsp.Formants[2].Z1L, F2Z2L = PowertrainDsp.Formants[2].Z2L,
          F2Z1R = PowertrainDsp.Formants[2].Z1R, F2Z2R = PowertrainDsp.Formants[2].Z2R;
    const bool bExhLpOn = !PowertrainDsp.ExhaustLp.bBypass;
    const float ELB0 = PowertrainDsp.ExhaustLp.B0, ELB1 = PowertrainDsp.ExhaustLp.B1, ELB2 = PowertrainDsp.ExhaustLp.B2,
                ELA1 = PowertrainDsp.ExhaustLp.A1, ELA2 = PowertrainDsp.ExhaustLp.A2;
    float ELZ1L = PowertrainDsp.ExhaustLp.Z1L, ELZ2L = PowertrainDsp.ExhaustLp.Z2L,
          ELZ1R = PowertrainDsp.ExhaustLp.Z1R, ELZ2R = PowertrainDsp.ExhaustLp.Z2R;

    for (int32 I = 0; I < Count; ++I)
    {
        SubPhase32 += SubStep32;

        if ((I & 3) == 0)
        {
            const float NoiseSample = PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.RoughLp1 += RoughCoef * (NoiseSample - PowertrainDsp.RoughLp1);
            PowertrainDsp.RoughLp2 += RoughCoef * (PowertrainDsp.RoughLp1 - PowertrainDsp.RoughLp2);
            PowertrainDsp.ImepLp += ImepCoef * (PowertrainDsp.RoughLp2 - PowertrainDsp.ImepLp);
            MechBreath = 1.f + PS::MechBreathImep * PowertrainDsp.ImepLp + PS::MechBreathRough * PowertrainDsp.RoughLp2;

            if (bUseOverrunFx)
            {
                const float BNoise = PowertrainDsp.RoughRng.NextSigned();
                PowertrainDsp.OverrunBurbleLp += BurbleLpCoef * (BNoise - PowertrainDsp.OverrunBurbleLp);
                const float Gate = FMath::Max(0.f, PowertrainDsp.RoughLp2 * 1.8f + PS::SnapBaseAmp * BNoise - PS::AccelBloomScale);
                PowertrainDsp.OverrunBurbleEnv += PS::ShiftEdgeCutOff * (Gate - PowertrainDsp.OverrunBurbleEnv);
            }
            else
            {
                PowertrainDsp.OverrunBurbleEnv *= PS::LashMonoPosScale;
            }
        }

        const float SubSin = LutTable[(SubPhase32 + 0x00100000u) >> 21];
        float EngL = WaveExhL[I];
        float EngR = WaveExhR[I];

        // Zone -1 Negative-Torque Overrun: hollow exhaust-backpressure resonance + internal manifold burble.
        if (bUseOverrunFx)
        {
            float HolL = EngL, HolR = EngR;
            PowertrainDsp.OverrunHollowBp.Process(HolL, HolR);
            const float ColdHollowBoost = 1.f + PA::OverrunColdVacuumGain * ColdVacuumFrac;
            const float BurbleWave = PowertrainDsp.OverrunBurbleLp * PowertrainDsp.OverrunBurbleEnv * OverrunBurbleLevel
                * (0.65f + 0.35f * SubSin) * (1.f - 0.35f * ColdVacuumFrac);
            EngL += HolL * OverrunHollowMix * ColdHollowBoost + BurbleWave;
            EngR += HolR * OverrunHollowMix * ColdHollowBoost + BurbleWave * 0.94f;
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

        // Audio 1.3 Pillar 1: ExhaustHeat-coupled hot tailpipe multi-pulse thermal overrun crackle.
        if (bUseThermalCrackle)
        {
            const float CNzL = PowertrainDsp.RoughRng.NextSigned();
            const float CNzR = PS::SnapSpanAmp * CNzL + PS::SnapBaseAmp * PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.ThermalCrackleSubPhase += ThermalCrackleSubPhaseStep;
            if (PowertrainDsp.ThermalCrackleSubPhase > 2.f * UE_PI) PowertrainDsp.ThermalCrackleSubPhase -= 2.f * UE_PI;
            const float SubPulse = FMath::Sin(PowertrainDsp.ThermalCrackleSubPhase) * PowertrainDsp.ThermalCrackleSubEnv * PS::SnapRevSpan;
            const float PipeL = FastTanh(PowertrainDsp.ThermalCrackleBpL.Tick(CNzL) * PS::CrackleDriveScale + SubPulse) * ThermalCrackleOutGain;
            const float PipeR = FastTanh(PowertrainDsp.ThermalCrackleBpR.Tick(CNzR) * PS::CrackleDriveScale + SubPulse) * ThermalCrackleOutGain;
            EngL += PipeL;
            EngR += PipeR;
        }

        // Channel E: Inject pre-filter exhaust relight / blip crack + route waveguide-native backfire tap to reverb!
        if (bHasPreExh)
        {
            const float BfL = PreExhL[I] * PreExhMakeup;
            const float BfR = PreExhR[I] * PreExhMakeup;
            EngL += BfL;
            EngR += BfR;
            if (RevSendBufL && RevSendBufR)
            {
                RevSendBufL[I] += BfL * BackfireSpatialSend;
                RevSendBufR[I] += BfR * BackfireSpatialSend;
            }
        }
        if (bWantBfTap)
        {
            RevSendBufL[I] += WaveBfTapL[I] * BackfireSpatialSend * 1.15f;
            RevSendBufR[I] += WaveBfTapR[I] * BackfireSpatialSend * 1.15f;
        }

        // Register-resident cavity trim (<= +/-3.2 dB) + boost-coupled HF LP.
        if (bF0On)
        {
            const float YL = F0B0 * EngL + F0Z1L; F0Z1L = F0B1 * EngL - F0A1 * YL + F0Z2L; F0Z2L = F0B2 * EngL - F0A2 * YL; EngL = YL;
            const float YR = F0B0 * EngR + F0Z1R; F0Z1R = F0B1 * EngR - F0A1 * YR + F0Z2R; F0Z2R = F0B2 * EngR - F0A2 * YR; EngR = YR;
        }
        if (bF1On)
        {
            const float YL = F1B0 * EngL + F1Z1L; F1Z1L = F1B1 * EngL - F1A1 * YL + F1Z2L; F1Z2L = F1B2 * EngL - F1A2 * YL; EngL = YL;
            const float YR = F1B0 * EngR + F1Z1R; F1Z1R = F1B1 * EngR - F1A1 * YR + F1Z2R; F1Z2R = F1B2 * EngR - F1A2 * YR; EngR = YR;
        }
        if (bF2On)
        {
            const float YL = F2B0 * EngL + F2Z1L; F2Z1L = F2B1 * EngL - F2A1 * YL + F2Z2L; F2Z2L = F2B2 * EngL - F2A2 * YL; EngL = YL;
            const float YR = F2B0 * EngR + F2Z1R; F2Z1R = F2B1 * EngR - F2A1 * YR + F2Z2R; F2Z2R = F2B2 * EngR - F2A2 * YR; EngR = YR;
        }
        if (bExhLpOn)
        {
            const float YL = ELB0 * EngL + ELZ1L; ELZ1L = ELB1 * EngL - ELA1 * YL + ELZ2L; ELZ2L = ELB2 * EngL - ELA2 * YL; EngL = YL;
            const float YR = ELB0 * EngR + ELZ1R; ELZ1R = ELB1 * EngR - ELA1 * YR + ELZ2R; ELZ2R = ELB2 * EngR - ELA2 * YR; EngR = YR;
        }

        // Node C: Continuous camera-yaw exhaust directivity & physical fender/side-exit spatialization.
        EngL *= ExhaustYawScale;
        EngR *= ExhaustYawScale;
        if (bApplyLookBackLp)
        {
            PowertrainDsp.LookBackLpL += LookBackHfCoef * (EngL - PowertrainDsp.LookBackLpL);
            PowertrainDsp.LookBackLpR += LookBackHfCoef * (EngR - PowertrainDsp.LookBackLpR);
            EngL = PowertrainDsp.LookBackLpL;
            EngR = PowertrainDsp.LookBackLpR;
        }
        else
        {
            PowertrainDsp.LookBackLpL = EngL;
            PowertrainDsp.LookBackLpR = EngR;
        }
        if (FenderHpCoef > 0.f)
        {
            // Apply right-fender exhaust HF bias strictly > 460 Hz so sub-bass (< 360 Hz) stays 100% mono-coherent!
            PowertrainDsp.FenderHpLpL += FenderHpCoef * (EngL - PowertrainDsp.FenderHpLpL);
            PowertrainDsp.FenderHpLpR += FenderHpCoef * (EngR - PowertrainDsp.FenderHpLpR);
            const float HfL = EngL - PowertrainDsp.FenderHpLpL;
            const float HfR = EngR - PowertrainDsp.FenderHpLpR;
            EngL -= HfL * ExhaustRightHfBias;
            EngR += HfR * ExhaustRightHfBias;
        }

        // Node A: Physical throttle-coupled carbon plenum intake Helmholtz + airbox suction + throttle snap.
        float StemInL = WaveInL[I] * IntakePerspScale;
        float StemInR = WaveInR[I] * IntakePerspScale;
        if (bUseThrottleSnap)
        {
            float SnL = PowertrainDsp.RoughRng.NextSigned();
            float SnR = PS::BfZoneHoodScale * SnL + PS::IntakeMixBase * PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.ThrottleSnapBp.Process(SnL, SnR);
            const float SnapPulse = (PS::SnapSpanAmp + PS::SnapBaseAmp * SubSin) * ThrottleSnapOutGain;
            StemInL += FastTanh(SnL * PS::SnapDriveScale) * SnapPulse;
            StemInR += FastTanh(SnR * PS::SnapDriveScale) * SnapPulse;
        }

        // Waveguide-native Twin-Turbocharger continuous compressor spool + charge-pipe rush + surge flutter (Node A).
        const float TbL = bUseTurboWave ? (WaveTurboL[I] * MechBreath) : 0.f;
        const float TbR = bUseTurboWave ? (WaveTurboR[I] * MechBreath) : 0.f;

        // Perspective bulkhead attenuation on Node C (Exhaust), plus crisp 1.25-6.2 kHz ITB/valvetrain
        // induction routed to Node A (post-FIR) on mounted views (Onboard/Hood/Roof/Bumper).
        float OutExhL = EngL * ExhaustRearScale;
        float OutExhR = EngR * ExhaustRearScale;
        if (bUseHood)
        {
            float CabL = EngL, CabR = EngR;
            PowertrainDsp.CabinLp.Process(CabL, CabR);
            OutExhL = FMath::Lerp(EngL, CabL, CabinBlend) * ExhaustRearScale;
            OutExhR = FMath::Lerp(EngR, CabR, CabinBlend) * ExhaustRearScale;
            PowertrainDsp.CabinRes.Process(OutExhL, OutExhR);
            OutExhL *= HoodOutScale;
            OutExhR *= HoodOutScale;
        }
        if (bUseHoodInductionNodeA)
        {
            float ItbL = EngL, ItbR = EngR;
            PowertrainDsp.IntakeBp.Process(ItbL, ItbR);
            StemInL += ItbL * NaItbHoodGain;
            StemInR += ItbR * NaItbHoodGain;
        }

        // Node B: Authentic 660-1,650 Hz dual-shaft straight-cut gearbox mesh + Channel M mechanical dog-ring/lash.
        const float GbL = WaveGbL[I] * MechBreath * GbHoodLift;
        const float GbR = WaveGbR[I] * MechBreath * GbHoodLift;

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

        // Route Node B (Chassis/Mech) + Node C (Exhaust) through 128/256-tap SIMD FIR;
        // keep Node A (Plenum Intake + Turbo) + crisp bulkhead-coupled Gearbox mesh un-smeared post-FIR!
        NodeBodyExhL[I] = OutExhL + MechL;
        NodeBodyExhR[I] = OutExhR + MechR;
        NodeIntakeL[I]  = StemInL + TbL + GbL;
        NodeIntakeR[I]  = StemInR + TbR + GbR;
    }
    PowertrainDsp.Formants[0].Z1L = F0Z1L; PowertrainDsp.Formants[0].Z2L = F0Z2L;
    PowertrainDsp.Formants[0].Z1R = F0Z1R; PowertrainDsp.Formants[0].Z2R = F0Z2R;
    PowertrainDsp.Formants[1].Z1L = F1Z1L; PowertrainDsp.Formants[1].Z2L = F1Z2L;
    PowertrainDsp.Formants[1].Z1R = F1Z1R; PowertrainDsp.Formants[1].Z2R = F1Z2R;
    PowertrainDsp.Formants[2].Z1L = F2Z1L; PowertrainDsp.Formants[2].Z2L = F2Z2L;
    PowertrainDsp.Formants[2].Z1R = F2Z1R; PowertrainDsp.Formants[2].Z2R = F2Z2R;
    PowertrainDsp.ExhaustLp.Z1L = ELZ1L; PowertrainDsp.ExhaustLp.Z2L = ELZ2L;
    PowertrainDsp.ExhaustLp.Z1R = ELZ1R; PowertrainDsp.ExhaustLp.Z2R = ELZ2R;

    // Audio 1.2 Pillar 2 + Audio 2.1 Pillar B: Multi-plate sintered carbon clutch chatter (Node B)
    // and Hood carbon-monocoque transient excitation (deduplicated against 256-tap FIR 76-92 Hz static chest!).
    {
        namespace DA = DrivelineAcoustics;
        const float HoodAmtP2 = ConductAmt;
        if (PowertrainDsp.ClutchChatterEnv > PS::SnapActiveEps)
        {
            const float GrainCoef = ComputeOnePoleLpCoef(Rate, DA::ClutchGrainLpHz);
            const float ChatGain = PowertrainDsp.ClutchChatterEnv * DA::ClutchMasterGain
                * FMath::Lerp(1.f, DA::ClutchHoodBoost, HoodAmtP2);
            for (int32 I = 0; I < Count; ++I)
            {
                const float Nz = PowertrainDsp.RoughRng.NextSigned();
                PowertrainDsp.ClutchGrainLp += GrainCoef * (Nz - PowertrainDsp.ClutchGrainLp);
                const float GrainMod = PS::SnapSpanAmp + PS::SnapRevSpan * FMath::Clamp(PowertrainDsp.ClutchGrainLp * PS::LegacyOverrunThrSlope, -PS::DownBlipPriority, 1.f);
                const float DryChatter = (0.75f * PowertrainDsp.ClutchChatterBp0.Tick(Nz)
                                        + PS::SnapRevSpan * PowertrainDsp.ClutchChatterBp1.Tick(Nz)) * GrainMod * ChatGain;
                NodeBodyExhL[I] += DryChatter;
                NodeBodyExhR[I] += DryChatter * PS::OverrunOffMixScale;
            }
        }

        PowertrainDsp.MonocoqueExciteEnv *= FMath::Exp(-SubDt / DA::MonocoqueExciteDecaySec);
        if (HoodAmtP2 > 0.02f)
        {
            // Keep transient shift/LSD structural thump alive while trimming steady-state base gain
            // because the 256-tap Cockpit/Hood FIR already provides coherent 76-92 Hz carbon chest!
            const float LsdLock = FMath::Clamp(State.LsdLockTorqueNorm, 0.f, 1.5f);
            const float MonoDrive = HoodAmtP2 * CutMul * (DA::MonocoqueBaseGain * 0.35f * LoadSmooth
                + DA::MonocoqueShiftExcite * PowertrainDsp.MonocoqueExciteEnv
                + DA::MonocoqueLsdExcite * LsdLock);
            if (MonoDrive > PA::ActiveOrderEpsilon)
            {
                for (int32 I = 0; I < Count; ++I)
                {
                    const float Vib = PowertrainDsp.RoughLp1 * PS::SnapRevSpan + PowertrainDsp.RoughRng.NextSigned() * PS::ShiftEdgeCutOff;
                    const float SubL = PowertrainDsp.MonocoqueSubBpL.Tick(NodeBodyExhL[I] * PS::SnapRevBase + Vib);
                    const float SubR = PowertrainDsp.MonocoqueSubBpR.Tick(NodeBodyExhR[I] * PS::SnapRevBase + Vib * PS::UpshiftBarkPitchBase);
                    NodeBodyExhL[I] += FastTanh(SubL * PS::MonoDriveScale) * MonoDrive * PS::MonoOutScale;
                    NodeBodyExhR[I] += FastTanh(SubR * PS::MonoDriveScale) * MonoDrive * PS::MonoOutScale;
                }
            }
        }
    }

    // Audio 4.0 Wave 4.0B: Apply zero-latency 2048-tap (42.67 ms) partitioned modal IR convolver
    // selectively to Node B (Chassis/Mech) + Node C (Exhaust), keeping Node A (Intake/Turbo/Gearbox) phase-clean!
    PowertrainDsp.PartitionedIrConvolver.ProcessBlock(NodeBodyExhL, NodeBodyExhR, Count);
    for (int32 I = 0; I < Count; ++I)
    {
        EgoBus.BufL[I] += NodeBodyExhL[I] + NodeIntakeL[I];
        EgoBus.BufR[I] += NodeBodyExhR[I] + NodeIntakeR[I];
    }

    PowertrainDsp.CrankPhase720 += CrankInc720 * double(Count);
    PowertrainDsp.CrankPhase720 -= FMath::FloorToDouble(PowertrainDsp.CrankPhase720);
}

void FVoice::RenderEvPowertrainSubBlock(int32 Count)
{
    namespace PA = PowertrainAcoustics;
    namespace PS = PowertrainSynthTuning;
    const FEvAudioProfile& EvProf = GetEvAudioProfile();

    if (!PowertrainDsp.bEvFiltersInit)
    {
        for (int32 K = 0; K < FEvAudioProfile::NumFormants; ++K)
        {
            PowertrainDsp.EvFormants[K].Reset();
            PowertrainDsp.EvFormants[K].SetPeaking(Rate,
                EvProf.HousingFormants[K].Hz, EvProf.HousingFormants[K].Q, EvProf.HousingFormants[K].GainDb);
        }
        PowertrainDsp.EvHousingLp.Reset();
        PowertrainDsp.EvHousingLp.SetLowPass(Rate, EvProf.HousingLpHz, PS::ButterworthQ);
        PowertrainDsp.EvCabinRes.Reset();
        PowertrainDsp.LastEvCabinResDb = -100.f;
        PowertrainDsp.bEvFiltersInit = true;
    }

    const float SubDt = Dt * float(Count);
    const float SubSlow = ComputeRateEnvCoef(SubDt, PA::SubSlowRateHz);

    const float SpeedKph = FMath::Clamp(State.SpeedKph, 0.f, PS::EvMaxSpeedKph);
    const float SpeedNorm = Unit(SpeedKph / EvProf.RefMaxSpeedKph);
    const float MotorRpm = (State.MotorRpm > 10.f) ? State.MotorRpm : (SpeedNorm * EvProf.MaxMotorRpm);
    const float MotorNorm = Unit(MotorRpm / EvProf.MaxMotorRpm);
    const float DriveLoad = FMath::Clamp(
        (State.Wheel.bValid || State.MotorLoad > PS::SnapActiveEps)
            ? State.MotorLoad
            : (Unit(State.Throttle) * (PS::SnapBaseAmp + PS::SnapSpanAmp * Unit(SpeedKph / PS::EvSpeedGateKph))),
        0.f, 1.f);
    const float RegenLoad = FMath::Clamp(
        (State.Wheel.bValid || State.RegenLoad > PS::SnapActiveEps)
            ? State.RegenLoad
            : (Unit(-State.ForwardG * PS::EvRegenGScale) * Unit(SpeedKph / PS::EvRegenSpeedKph)),
        0.f, 1.f);
    LoadSmooth += SubSlow * (DriveLoad - LoadSmooth);
    Overrun += SubSlow * (RegenLoad - Overrun);
    const float RateScale = PA::ReferenceSampleRateHz / Rate;

    const double LowStep = double(FMath::Clamp(PS::EvLowStepBase + PS::EvLowStepSpan * FMath::Pow(MotorNorm, PS::EvLowStepExp), PS::EvLowStepMin, PS::EvLowStepMax)) * double(RateScale);
    const float LowPresence = FMath::Max(Unit(SpeedKph / 6.f), Unit(MotorRpm / 3500.f) * 0.75f)
        * (1.f - PS::SnapRevSpan * FMath::SmoothStep(PS::SnapRevBase, PS::LashMonoNegScale, MotorNorm));
    const float LowGain = (PS::EvMotorBreathDepth + PS::LegacyPopGainBase * LowPresence) * (PA::OverrunHollowMixScale + PS::BloomOverrunCut * FMath::Max(LoadSmooth, Overrun * PS::EvRegenGScale));

    const double HiStep = double(FMath::Clamp(PS::EvHiStepBase + PS::EvHiStepSpan * FMath::Pow(MotorNorm, PS::EvHiStepExp), PS::EvHiStepMin, PS::EvHiStepMax)) * double(RateScale);
    const float HiFade = FMath::SmoothStep(0.04f, PS::SnapBaseAmp, MotorNorm);
    const float HiGain = HiFade * (PS::LegacyPopGainBase + PS::ThroatClutchFloor * MotorNorm) * (PS::IntakeMixBase + PS::UpshiftBarkPitchBase * LoadSmooth) * (1.f - PS::ActuatorClickDnGain * Overrun);

    const double TqStep = double(FMath::Clamp(PS::EvTqStepBase + PS::EvTqStepSpan * MotorNorm, PS::EvTqStepMin, PS::EvTqStepMax)) * double(RateScale);
    const float TqGain = LoadSmooth * LoadSmooth * (PS::GbClutchFloor + PS::BloomOverrunCut * Unit(SpeedKph / 25.f));

    const double RgStep = double(FMath::Clamp(PS::EvRgStepBase + PS::EvRgStepSpan * MotorNorm * (1.f - PS::LegacyPopPitchJitter * Overrun), PS::EvRgStepMin, PS::EvRgStepMax)) * double(RateScale);
    const float RgGain = Overrun * Unit(SpeedKph / PS::WallSlapMaxDistClampM) * (0.5f + PS::ActuatorClickDnGain * MotorNorm);

    const float SicCarrierHz = (MotorNorm < EvProf.SicMidThresholdNorm) ? EvProf.SicCarrierLoHz
        : ((MotorNorm < EvProf.SicHiThresholdNorm) ? EvProf.SicCarrierMidHz : EvProf.SicCarrierHiHz);
    const float SicSpreadHz = (MotorNorm >= EvProf.SicHiThresholdNorm) ? EvProf.SicSpreadHiHz : EvProf.SicSpreadLoHz;
    const float SicHighSpdAtten = 1.f - EvProf.SicHighSpdAttenMax * FMath::SmoothStep(EvProf.SicHiThresholdNorm, PS::LashMonoNegScale, MotorNorm);
    const float StatorGrowlHz = EvProf.StatorBaseHz + EvProf.StatorSpanHz * MotorNorm;
    const float StatorPhaseStep = 2.f * UE_PI * StatorGrowlHz * Dt;
    const float MovingEv = Unit(SpeedKph / PS::EvMovingSpeedKph);
    const float SicCarrierGain = MovingEv * (EvProf.SicBaseGain + EvProf.SicLoadGain * FMath::Max(LoadSmooth, Overrun * PS::DownBlipPriority)) * SicHighSpdAtten;
    const float StatorGrowlGain = MovingEv * LoadSmooth * LoadSmooth * EvProf.StatorGrowlGain;

    const float EvCtrlRate = Rate / PA::ControlRateSubDiv;
    const float EvSicWanderCoef = ComputeOnePoleLpCoef(EvCtrlRate, EvProf.SicWanderLpHz);
    const float EvDriftCoef = ComputeOnePoleLpCoef(EvCtrlRate, EvProf.MotorDriftLpHz);
    const float EvSweepRate = EvProf.SicSweepRateHz * (Dt * PA::ControlRateSubDiv);
    const float HighSpdBeatDepth = EvProf.HighSpdBeatDepth * FMath::SmoothStep(PS::EvBeatStartNorm, PS::EvBeatFullNorm, MotorNorm);
    float SicPhaseStep = 2.f * UE_PI * SicCarrierHz * Dt;
    float EvMotorBreath = 1.f;
    double LowStepMod = LowStep;
    double HiStepMod = HiStep;
    double TqStepMod = TqStep;

    const float HoodAmt = Unit(State.Hood);
    const float TargetEvCabDb = EvProf.CabinResMaxDb * HoodAmt;
    if (FMath::Abs(TargetEvCabDb - PowertrainDsp.LastEvCabinResDb) > PA::CabinResRetuneDeltaDb)
    {
        PowertrainDsp.EvCabinRes.SetPeaking(Rate, EvProf.CabinResHz, EvProf.CabinResQ, TargetEvCabDb);
        PowertrainDsp.LastEvCabinResDb = TargetEvCabDb;
    }

    const float CabinBoost = 1.f + EvProf.CabinBoostHood * HoodAmt;
    const float FarRoll = 1.f - PS::FarRollAtten * Unit(State.Far);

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
            const float SicModNorm = FMath::Clamp(PS::SnapSpanAmp * Tri + PS::SnapBaseAmp * PowertrainDsp.EvSicWanderLp * PS::BfZoneUnderpassMul, -1.f, 1.f);
            const float InstantSicHz = SicCarrierHz + SicSpreadHz * SicModNorm;
            SicPhaseStep = 2.f * UE_PI * InstantSicHz * Dt;
            const float MotorModNorm = FMath::Clamp(0.70f * Tri + PS::DriveClutchSpan * PowertrainDsp.EvMotorDriftLp * PS::BfZoneUnderpassMul, -1.f, 1.f);
            EvMotorBreath = 1.f + PS::EvMotorBreathDepth * MotorModNorm;
            const double BeatScale = 1.0 + double(HighSpdBeatDepth * MotorModNorm);
            LowStepMod = LowStep * BeatScale;
            HiStepMod = HiStep * BeatScale;
            TqStepMod = TqStep * (1.0 - double(HighSpdBeatDepth * PS::LashMonoPosScale * MotorModNorm));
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
            + PS::EvStatorHarm2Gain * FMath::Sin(2.f * PowertrainDsp.EvStatorPhase + PS::EvStatorHarm2Phase)) * StatorGrowlGain;
        const float SicMod = PS::BfZoneHoodScale + PS::IntakeMixBase * FMath::Sin(PowertrainDsp.EvStatorPhase * 0.25f);
        const float SicL = FMath::Sin(PowertrainDsp.EvCarrierPhase) * SicMod * SicCarrierGain;
        const float SicR = FMath::Sin(PowertrainDsp.EvCarrierPhase + PS::EvSicRightPhase) * SicMod * SicCarrierGain;

        const float HiMod = HiGain * EvMotorBreath;
        float L = (LowL * LowGain + HiL * HiMod + TqL * TqGain + RgL * RgGain + StatorSig + SicL) * CabinBoost;
        float R = (LowR * LowGain + HiR * HiMod + TqR * TqGain + RgR * RgGain + StatorSig + SicR) * CabinBoost;

        PowertrainDsp.EvFormants[0].Process(L, R);
        PowertrainDsp.EvFormants[1].Process(L, R);
        PowertrainDsp.EvFormants[2].Process(L, R);
        PowertrainDsp.EvHousingLp.Process(L, R);
        if (HoodAmt > PS::SnapActiveEps)
            PowertrainDsp.EvCabinRes.Process(L, R);

        const float Mid = 0.5f * (L + R);
        const float Side = 0.5f * (L - R);
        EgoBus.BufL[I] += Mid + EvProf.StereoSideKeep * Side;
        EgoBus.BufR[I] += Mid - EvProf.StereoSideKeep * Side;
    }
}
}
