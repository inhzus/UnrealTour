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
    namespace PA = PowertrainAcoustics;
    namespace PS = PowertrainSynthTuning;
    const float HoodAmt = Unit(State.Hood);
    if (PowertrainDsp.LastFirProfile != State.Profile || FMath::Abs(HoodAmt - PowertrainDsp.LastFirHood) > PA::FirHoodRetuneThresh)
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
    namespace PS = PowertrainSynthTuning;
    const FEngineAudioProfile& EngProf = GetEngineAudioProfile(State.Profile);
    const int32 OnCount = FMath::Clamp(EngProf.OnCount, 1, FEngineAudioProfile::MaxOnBands);
    const int32 OffCount = FMath::Clamp(EngProf.OffCount, 1, FEngineAudioProfile::MaxOffBands);
    const float SubDt = Dt * float(Count);
    const float SubFast = ComputeRateEnvCoef(SubDt, PA::SubFastRateHz);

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
    const float RateScale = PA::ReferenceSampleRateHz / Rate;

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

    const bool bLimWant = State.bPhysicsGearbox ? State.bPhysicsLimiter :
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
            TriggerEgoOneShot(EngProf.WastegateFlutterGroup, PS::TurboShiftPitchBase + PS::TurboShiftPitchSpan * TurboBoost,
                EngProf.TurboFlutterShiftGain * TurboBoost, PS::TurboShiftPriority, false);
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
    if (!bHasWave0Telemetry && Overrun > PS::LegacyPopOverrunGate && Thr < PS::LegacyPopThrGate && Cut < PS::LegacyPopCutGate && PopCooldown <= 0.f)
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
            PowertrainDsp.ThermalCrackleEnv = FMath::Max(PowertrainDsp.ThermalCrackleEnv, PulseAmp);
            PowertrainDsp.ThermalCrackleSubEnv = FMath::Max(PowertrainDsp.ThermalCrackleSubEnv, PulseAmp * PS::CrackleSubEnvScale);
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

    const float ClutchBloom = FMath::Lerp(PS::ClutchBloomMin, 1.0f, ClutchSmooth);
    const float AccelBloom = Unit(FMath::Max(RpmRateSmooth, 0.f) / PS::AccelBloomRefRpmS) * PS::AccelBloomScale;
    const float BloomEnv = Unit(LoadSmooth * ClutchBloom + AccelBloom) * (1.f - PS::BloomOverrunCut * Overrun);
    const float HalfOrderHz = Rpm / PA::FourStrokeRpmToHalfOrderHz;

    float OrderGain[FCombustionOrderSpec::NumOrders];
    const float EgoCoreNorm = ComputeOrderSpecCoreNorm(EngProf.Orders);
    ComputeCrankOrderGains<true>(EngProf.Orders, EgoCoreNorm, HalfOrderHz, Rate, BloomEnv, Rev, Overrun, CoastZone, ClutchSmooth, OrderGain);

    int32 OnHi = OnCount - 1;
    for (int32 I = 0; I < OnCount; ++I)
    {
        if (Rpm <= EngProf.OnRpms[I]) { OnHi = I; break; }
    }
    const int32 OnLo = FMath::Max(0, OnHi - 1);
    const float OnSpan = FMath::Max(EngProf.OnRpms[OnHi] - EngProf.OnRpms[OnLo], 1.f);
    const float OnAlpha = (OnLo == OnHi) ? 0.f : Unit((Rpm - EngProf.OnRpms[OnLo]) / OnSpan);
    const float OnWLo = FMath::Cos(OnAlpha * PS::HalfPi);
    const float OnWHi = FMath::Sin(OnAlpha * PS::HalfPi);
    const double OnPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnLo], 1.f), PS::SamplePitchMin, PS::SamplePitchMax)) * double(RateScale) * PitchJitter * ReboundPitchMul;
    const double OnPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OnRpms[OnHi], 1.f), PS::SamplePitchMin, PS::SamplePitchMax)) * double(RateScale) * PitchJitter * ReboundPitchMul;

    const float PartOff = FMath::Pow(Unit(1.f - LoadSmooth), PS::PartOffExp) * PS::PartOffScale * Unit((Rpm - PS::PartOffRpmBase) / PS::PartOffRpmSpan);
    const float OffMix = Unit(FMath::Max(Overrun * PS::OverrunOffMixScale, PartOff));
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
        OffWLo = FMath::Cos(OffAlpha * PS::HalfPi);
        OffWHi = FMath::Sin(OffAlpha * PS::HalfPi);
        OffPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffLo], 1.f), PS::SamplePitchMin, PS::SamplePitchMax)) * double(RateScale) * PitchJitter * ReboundPitchMul;
        OffPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.OffRpms[OffHi], 1.f), PS::SamplePitchMin, PS::SamplePitchMax)) * double(RateScale) * PitchJitter * ReboundPitchMul;
    }

    const FSample* OnSampleLo = Bank->GetSample(EngProf.OnSamples[OnLo]);
    const FSample* OnSampleHi = Bank->GetSample(EngProf.OnSamples[OnHi]);
    const FSample* OffSampleLo = bUseOff ? Bank->GetSample(EngProf.OffSamples[OffLo]) : nullptr;
    const FSample* OffSampleHi = bUseOff ? Bank->GetSample(EngProf.OffSamples[OffHi]) : nullptr;
    const FSample* GbSample = Bank->GetSample(EngProf.GearboxSample);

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
        InWLo = FMath::Cos(InAlpha * PS::HalfPi);
        InWHi = FMath::Sin(InAlpha * PS::HalfPi);
        InPitch0 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.IntakeRpms[InLo], 1.f), PS::SamplePitchMin, PS::IntakePitchMax)) * double(RateScale) * PitchJitter * ReboundPitchMul;
        InPitch1 = double(FMath::Clamp(Rpm / FMath::Max(EngProf.IntakeRpms[InHi], 1.f), PS::SamplePitchMin, PS::IntakePitchMax)) * double(RateScale) * PitchJitter * ReboundPitchMul;
        InSampleLo = Bank->GetSample(EngProf.IntakeSamples[InLo]);
        InSampleHi = (InHi != InLo) ? Bank->GetSample(EngProf.IntakeSamples[InHi]) : nullptr;
    }

    const float OnWeight = FMath::Cos(OffMix * PS::HalfPi);
    const float OffWeight = FMath::Sin(OffMix * PS::HalfPi) * FMath::Lerp(1.f, EngProf.OffLoadGainScale, Overrun);

    const float IdleFloor = EngProf.IdleFloorBase + EngProf.IdleFloorRise * FMath::SmoothStep(EngProf.MinRpm, PS::IdleSmoothHiRpm, Rpm);
    const float RpmBuild = EngProf.RpmBuildBase + EngProf.RpmBuildScale * FMath::Pow(Rev, EngProf.RpmBuildExp);
    const float LoadBoost = EngProf.LoadBoostBase + EngProf.LoadBoostScale * LoadSmooth;
    const float SustainedLimRelief = FMath::Lerp(1.0f, PS::SustainedLimReliefLo, Unit((LimiterHoldSec - PS::LimiterSustStartSec) / PS::LimiterSustSpanSec));
    const float CutMul = (1.f - EngProf.ShiftCutDepth * Cut)
        * (1.f - EngProf.LimiterCutDepth * SustainedLimRelief * LimiterCut)
        * TcCutMul;
    const float IntakeCutMul = (1.f - EngProf.ShiftCutDepth * Cut)
        * (1.f - EngProf.LimiterCutDepth * PS::IntakeLimCutScale * LimiterCut);
    const float AboveIdleCoast = FMath::SmoothStep(PS::IdleSmoothHiRpm, PS::AboveIdleCoastHiRpm, Rpm);
    const float CoastQuietMul = 1.f - PS::CoastQuietDepth * CoastZone * (1.f - LoadSmooth) * (1.f - ClutchSmooth) * AboveIdleCoast;
    const float EngGain = (IdleFloor + RpmBuild * LoadBoost) * CoastQuietMul * TorqueBiteMul * ReboundGainMul
        * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;

    const float SatDrive = 1.f + LoadSmooth * ClutchBloom * (EngProf.SatDriveBase + EngProf.SatDriveRev * Rev);
    const float SatAsym = EngProf.SatAsym * LoadSmooth * ClutchBloom * (PS::SatAsymBase + PS::SatAsymRev * Rev);
    const float SatNorm = 1.f / (1.f + PS::SatNormSlope * (SatDrive - 1.f));

    const bool bUseGearbox = (State.Gear > 0 && State.SpeedKph > PA::GearboxMinSpeedKph && GbSample != nullptr);
    double GbFinalStep = 0.0;
    double GbInputStep = 0.0;
    float GbGain = 0.f;
    float GbCoastBright = 0.f;
    const double MechPitchMod = 1.0 + double(PS::MechJitterScale) * (PitchJitter - 1.0);
    if (bUseGearbox)
    {
        const float SpeedNorm = Unit(State.SpeedKph / PA::GearboxRefSpeedKph);
        const int32 GearIdx = FMath::Clamp(State.Gear - 1, 0, 5);
        const float PhysRatio = FMath::Max(EngProf.GearRatios[GearIdx], 0.5f);
        const float FinalPitch = FMath::Clamp(
            EngProf.GearboxFinalBasePitch + EngProf.GearboxFinalSpeedSlope * SpeedNorm,
            PA::GearboxPitchMin, PA::GearboxPitchMax);
        const float ToothFactor = FMath::Pow(PhysRatio / PS::GbToothRefRatio, PS::GbToothExp) * PA::GearMeshPitchBias[GearIdx];
        const float CoastFlankShift = FMath::Lerp(1.f, PA::GearCoastFlankShiftHz[GearIdx], Overrun);
        const float InputPitch = FMath::Clamp(
            (EngProf.GearboxInputBasePitch + EngProf.GearboxInputRpmSlope * (Rpm / PS::GbInputRpmRef) * ToothFactor) * CoastFlankShift,
            PS::GbInputMinPitch, PA::GearboxPitchMax);
        PowertrainDsp.LastGbFinalPitch = FinalPitch;
        PowertrainDsp.LastGbInputPitch = InputPitch;

        GbFinalStep = double(FinalPitch) * double(RateScale) * MechPitchMod;
        GbInputStep = double(InputPitch) * double(RateScale) * MechPitchMod;

        const float AbsDrv = bHasWave0Telemetry
            ? FMath::Abs(SignedDrvSmooth)
            : FMath::Max(LoadSmooth, Overrun * PS::SnapRevBase);
        const float TwistLoadShimmer = 1.f + PA::GearboxTwistLoadModMax * FMath::Clamp(AbsTwistVel / PA::TwistVelFullScaleRadS, 0.f, 1.f);
        const float ChurnDamp = 1.f - PA::GearOilChurnDamp[GearIdx] * (1.f - SpeedNorm);
        const float GbShiftUnload = 1.f - PS::GbShiftUnloadDepth * Cut;
        const float GbClutchScale = FMath::Lerp(PS::GbClutchFloor, 1.0f, ClutchSmooth);
        const float GbLoad = (PS::GbLoadFloor + PS::GbLoadSpan * AbsDrv) * GbShiftUnload * GbClutchScale * TwistLoadShimmer * ChurnDamp;
        GbGain = Unit(State.SpeedKph / PS::GbSpeedRefKph) * (PS::GbGainBase + PS::GbGainSpan * SpeedNorm) * GbLoad
            * (1.f + EngProf.GearboxHoodBoost * State.Hood) * EngProf.GearboxGainScale;
        GbCoastBright = EngProf.GearboxCoastBrightness * Overrun * PA::GearboxCoastBrightScale;
    }
    else
    {
        PowertrainDsp.LastGbFinalPitch = 0.f;
        PowertrainDsp.LastGbInputPitch = 0.f;
    }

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
            const float FlutterPitch = PS::TurboFlutterPitchBase + PS::TurboFlutterPitchSpan * PrevTurboBoost + PS::DriveZoneOffset * Rng.NextSigned();
            const float FlutterGain = EngProf.TurboFlutterGain * DumpScale * FMath::SmoothStep(PS::DriveClutchOffset, PS::LashMonoPosScale, PrevTurboBoost);
            TriggerEgoOneShot(EngProf.WastegateFlutterGroup, FlutterPitch, FlutterGain, PS::BfZoneHoodScale, false);
            TurboFlutterCooldown = PS::TurboFlutterCooldownSec;
            BoostDumpIntegral = 0.f;
        }

        TurboSample = Bank->GetSample(EngProf.TurboSpoolSample);
        if (TurboSample && TurboBoost > 0.04f)
        {
            const float TurboPitch = FMath::Lerp(EngProf.TurboPitchMin, EngProf.TurboPitchMax,
                Unit(PS::SnapBaseAmp * Rev + PS::SnapSpanAmp * TurboBoost));
            TurboStep = double(FMath::Clamp(TurboPitch, PS::TurboSpoolPitchMin, PS::TurboSpoolPitchMax)) * double(RateScale) * MechPitchMod;
            const float BoostEnv = FMath::SmoothStep(0.08f, PS::LashMonoNegScale, TurboBoost)
                * (PA::OverrunHollowMixScale + PS::BloomOverrunCut * LoadSmooth)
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

    const float HoodAmt = Unit(State.Hood);
    const float TargetCabinResDb = EngProf.CabinResDb * HoodAmt;
    if (FMath::Abs(TargetCabinResDb - PowertrainDsp.LastCabinResDb) > PA::CabinResRetuneDeltaDb)
    {
        PowertrainDsp.CabinRes.SetPeaking(Rate, EngProf.CabinResHz, EngProf.CabinResQ, TargetCabinResDb);
        PowertrainDsp.LastCabinResDb = TargetCabinResDb;
    }

    const float ExhaustRearScale = 1.f - EngProf.RearExhaustHoodAtten * HoodAmt;
    const float CabinBlend = EngProf.CabinLpWet * HoodAmt;
    const float IntakeMix = HoodAmt * EngProf.IntakePresence * (PS::IntakeMixBase + PS::IntakeMixLoad * EngProf.IntakeLoadBoost * LoadSmooth);
    const float HoodOutScale = FMath::Lerp(1.f, EngProf.HoodMakeupGain, HoodAmt);
    const float RoughDepth = EngProf.RoughnessAmpDepth * (PS::RoughDepthBase - PS::RoughDepthLoadCut * LoadSmooth);
    const float FarRoll = 1.f - PS::FarRollAtten * Unit(State.Far);

    const float IntakeOpen = EngProf.IntakeMinFloor
        + (1.f - EngProf.IntakeMinFloor) * FMath::Pow(Unit(FastThrottle), EngProf.IntakeThrottleExp);
    const float IntakePersp = FMath::Lerp(EngProf.IntakeChaseGain, EngProf.IntakeHoodGain, HoodAmt);
    const float IntakeStemGain = IntakeOpen * IntakePersp * (PS::IntakeStemRevBase + PS::IntakeStemRevSpan * FMath::Pow(Rev, PS::IntakeStemRevExp))
        * IntakeCutMul * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;
    const float IntakeHelmGain = EngProf.IntakeHelmholtzGain * FMath::Pow(Unit(FastThrottle), PS::IntakeHelmThrExp)
        * FMath::Lerp(PS::IntakeHelmChase, PS::IntakeHelmHood, HoodAmt) * (PS::SnapBaseAmp + PS::SnapSpanAmp * Rev) * IntakeCutMul
        * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;
    const bool bUseIntakeStem = (InSampleLo != nullptr && IntakeStemGain > PS::SnapActiveEps);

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
    const float MechPerspGain = FMath::Lerp(PA::MechChaseGain, PA::MechHoodGain, HoodAmt) * (1.f - PA::MechFarAtten * Unit(State.Far));

    FAudioBusStrip& EgoBus = Mixer.Bus(EAudioBus::EgoPowertrain);
    float EgoZoneRevBoost = 0.f;
    if (State.SpatialZone == ESpatialZoneKind::Grandstand)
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

    float BackfireSpatialSend = 0.f;
    if (bHasPreExh && (State.SpatialZone != ESpatialZoneKind::Open || State.WallDistanceM < State.WallMaxDistM || State.UnderpassReverbBoost > PS::WallSlapGainEps))
    {
        const float WallProx = (State.WallDistanceM < State.WallMaxDistM)
            ? Unit(1.f - State.WallDistanceM / FMath::Max(State.WallMaxDistM, 1.f)) : 0.f;
        const float ZoneAmt = (State.SpatialZone == ESpatialZoneKind::UnderpassBridge) ? PS::BfZoneUnderpass
            : ((State.SpatialZone == ESpatialZoneKind::Grandstand) ? PS::BfZoneGrandstand
            : ((State.SpatialZone == ESpatialZoneKind::ForestCorridor) ? PS::BfZoneForest
            : FMath::Max(WallProx * PS::BfZoneWallScale * State.WallReflScale, State.UnderpassReverbBoost * PS::BfZoneUnderpassMul)));
        BackfireSpatialSend = FMath::Clamp(ZoneAmt * FMath::Lerp(1.0f, PS::BfZoneHoodScale, HoodAmt), 0.f, PS::BfZoneMaxSend)
            * (EgoBus.bMuted ? 0.f : FMath::Max(EgoBus.Fader, 0.f));
    }
    float* RevSendBuf = (BackfireSpatialSend > PS::WallSlapGainEps) ? Mixer.GetReverbSendBuffer() : nullptr;
    const bool bUseThrottleSnap = (PowertrainDsp.ThrottleSnapEnv > PA::ActiveOrderEpsilon);
    const float ThrottleSnapOutGain = bUseThrottleSnap
        ? (PowertrainDsp.ThrottleSnapEnv * PA::ThrottleSnapMaxGain * SnapSpec.GainScale
            * FMath::Lerp(PS::SnapRevSpan, SnapSpec.HoodBias, HoodAmt) * IntakeCutMul * EngProf.MasterEngineGain)
        : 0.f;
    const bool bUseThermalCrackle = (PowertrainDsp.ThermalCrackleEnv > PA::ActiveOrderEpsilon);
    const float ThermalCrackleOutGain = bUseThermalCrackle
        ? (PowertrainDsp.ThermalCrackleEnv * CrackSpec.GainScale * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain)
        : 0.f;
    const float ThermalCrackleSubPhaseStep = 2.f * UE_PI * CrackSpec.SubPulseHz * Dt;

    const bool bUseHood = (HoodAmt > PS::SnapActiveEps);
    const bool bUseTurbo = (TurboSample != nullptr && TurboGain > PS::SnapActiveEps);
    const bool bUseTurboAir = (bUseTurbo && TurboAirOutGain > PS::SnapActiveEps);
    const bool bUseOverrunFx = (Overrun > 0.02f);
    const float OverrunHollowMix = Overrun * PA::OverrunHollowMixScale * (PS::SnapRevBase + PS::SnapRevSpan * Rev);
    const float OverrunBurbleLevel = Overrun * EngProf.OverrunBurbleGain * (PS::SnapRevBase + PS::SnapRevSpan * Rev + PS::SnapBaseAmp * Lift) * EngGain;
    const float BurbleLpCoef = ComputeOnePoleLpCoef(CtrlRate, PA::OverrunBurbleLpHz);
    const float TcPopLevel = PowertrainDsp.TcPopEnv * PA::TcPopOutGain * EngProf.MasterEngineGain * EngProf.EgoFormantMakeupGain;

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

    const bool bUseThroatLp = (PowertrainDsp.LastThroatHz < PA::ThroatLpBypassHz);
    const bool bUseIntakeHelm = (IntakeHelmGain > PS::SnapActiveEps);
    const bool bUseTcPop = (TcPopLevel > PS::SnapActiveEps);
    const float TexScaleOn = OnWeight * EngProf.TextureMixWeight;
    const float TexScaleOff = OffWeight * EngProf.TextureMixWeight;

    float Breath = 1.f + RoughDepth * (PS::BreathRoughWeight * PowertrainDsp.RoughLp2 + PS::BreathImepWeight * PowertrainDsp.ImepLp);
    float MechBreath = 1.f + PS::MechBreathImep * PowertrainDsp.ImepLp + PS::MechBreathRough * PowertrainDsp.RoughLp2;
    float EngGainBreath = EngGain * Breath;

    for (int32 I = 0; I < Count; ++I)
    {
        SubPhase32 += SubStep32;
        Sub3Phase32 += Sub3Step32;

        if ((I & 3) == 0)
        {
            const float NoiseSample = PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.RoughLp1 += RoughCoef * (NoiseSample - PowertrainDsp.RoughLp1);
            PowertrainDsp.RoughLp2 += RoughCoef * (PowertrainDsp.RoughLp1 - PowertrainDsp.RoughLp2);
            PowertrainDsp.ImepLp += ImepCoef * (PowertrainDsp.RoughLp2 - PowertrainDsp.ImepLp);
            Breath = 1.f + RoughDepth * (PS::BreathRoughWeight * PowertrainDsp.RoughLp2 + PS::BreathImepWeight * PowertrainDsp.ImepLp);
            MechBreath = 1.f + PS::MechBreathImep * PowertrainDsp.ImepLp + PS::MechBreathRough * PowertrainDsp.RoughLp2;
            EngGainBreath = EngGain * Breath;
            const float OddEvenTilt = PS::OddEvenTiltScale * PowertrainDsp.RoughLp2;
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
                const float Gate = FMath::Max(0.f, PowertrainDsp.RoughLp2 * 1.8f + PS::SnapBaseAmp * BNoise - PS::AccelBloomScale);
                PowertrainDsp.OverrunBurbleEnv += PS::ShiftEdgeCutOff * (Gate - PowertrainDsp.OverrunBurbleEnv);
            }
            else
            {
                PowertrainDsp.OverrunBurbleEnv *= PS::LashMonoPosScale;
            }
        }

        float CoreL = 0.f, CoreR = 0.f;
        for (int32 K = 0; K < ActiveOrderCount; ++K)
        {
            OrdPhaseL[K] += OrdStep[K];
            OrdPhaseR[K] += OrdStep[K];
            const float G = ActiveEffGain[K];
            CoreL += G * LutTable[OrdPhaseL[K] >> 21];
            CoreR += G * LutTable[OrdPhaseR[K] >> 21];
        }

        const float SubSin = LutTable[(SubPhase32 + 0x00100000u) >> 21];
        const float FiringPulse = PS::FiringPulseBase + PS::FiringPulseSpan * SubSin;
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
            const float CNzR = PS::SnapSpanAmp * CNzL + PS::SnapBaseAmp * PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.ThermalCrackleSubPhase += ThermalCrackleSubPhaseStep;
            if (PowertrainDsp.ThermalCrackleSubPhase > 2.f * UE_PI) PowertrainDsp.ThermalCrackleSubPhase -= 2.f * UE_PI;
            const float SubPulse = FMath::Sin(PowertrainDsp.ThermalCrackleSubPhase) * PowertrainDsp.ThermalCrackleSubEnv * PS::SnapRevSpan;
            const float PipeL = FastTanh(PowertrainDsp.ThermalCrackleBpL.Tick(CNzL) * PS::CrackleDriveScale + SubPulse) * ThermalCrackleOutGain;
            const float PipeR = FastTanh(PowertrainDsp.ThermalCrackleBpR.Tick(CNzR) * PS::CrackleDriveScale + SubPulse) * ThermalCrackleOutGain;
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
            float SnL = PowertrainDsp.RoughRng.NextSigned();
            float SnR = PS::BfZoneHoodScale * SnL + PS::IntakeMixBase * PowertrainDsp.RoughRng.NextSigned();
            PowertrainDsp.ThrottleSnapBp.Process(SnL, SnR);
            const float SnapPulse = (PS::SnapSpanAmp + PS::SnapBaseAmp * SubSin) * ThrottleSnapOutGain;
            StemInL += FastTanh(SnL * PS::SnapDriveScale) * SnapPulse;
            StemInR += FastTanh(SnR * PS::SnapDriveScale) * SnapPulse;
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
            const float InpShare = PS::GbInpShareBase + PS::GbInpShareOverrun * Overrun;
            const float FinShare = 1.f - InpShare;
            GbL = FinL * FinShare + InpL * InpShare;
            GbR = FinR * FinShare + InpR * InpShare;
            if (GbCoastBright > PA::ActiveOrderEpsilon)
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
                EgoBus.BufL[I] += DryChatter;
                EgoBus.BufR[I] += DryChatter * PS::OverrunOffMixScale;
            }
        }

        PowertrainDsp.MonocoqueExciteEnv *= FMath::Exp(-SubDt / DA::MonocoqueExciteDecaySec);
        if (HoodAmtP2 > 0.02f)
        {
            const float LsdLock = FMath::Clamp(State.LsdLockTorqueNorm, 0.f, 1.5f);
            const float MonoDrive = HoodAmtP2 * CutMul * (DA::MonocoqueBaseGain * LoadSmooth
                + DA::MonocoqueShiftExcite * PowertrainDsp.MonocoqueExciteEnv
                + DA::MonocoqueLsdExcite * LsdLock);
            if (MonoDrive > PA::ActiveOrderEpsilon)
            {
                for (int32 I = 0; I < Count; ++I)
                {
                    const float Vib = PowertrainDsp.RoughLp1 * PS::SnapRevSpan + PowertrainDsp.RoughRng.NextSigned() * PS::ShiftEdgeCutOff;
                    const float SubL = PowertrainDsp.MonocoqueSubBpL.Tick(EgoBus.BufL[I] * PS::SnapRevBase + Vib);
                    const float SubR = PowertrainDsp.MonocoqueSubBpR.Tick(EgoBus.BufR[I] * PS::SnapRevBase + Vib * PS::UpshiftBarkPitchBase);
                    EgoBus.BufL[I] += FastTanh(SubL * PS::MonoDriveScale) * MonoDrive * PS::MonoOutScale;
                    EgoBus.BufR[I] += FastTanh(SubR * PS::MonoDriveScale) * MonoDrive * PS::MonoOutScale;
                }
            }
        }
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
