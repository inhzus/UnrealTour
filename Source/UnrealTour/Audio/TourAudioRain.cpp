#include "TourSound.h"
#include "TourAudioRainProfile.h"

namespace TourSound
{
using namespace TourAudio;

namespace
{
FORCEINLINE float SafeFiniteRain(float V, float Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

FORCEINLINE void TriggerRainDropSlot(
    TourAudio::FRng& Rng,
    float Dt,
    bool bGT3,
    float RainSmooth,
    float CabinWeight,
    float NormalVelNorm,
    float BurstGainScale,
    float& OutOscX,
    float& OutOscY,
    float& OutCosW,
    float& OutSinW,
    float& OutClickEnv,
    float& OutBodyX,
    float& OutBodyY,
    float& OutBodyCosW,
    float& OutBodySinW,
    bool& bOutActive)
{
    namespace RA = RainAcoustics;
    const float U0 = Rng.NextUnit();
    const float U1 = Rng.NextUnit();
    const float U2 = Rng.NextUnit();

    // Windshield normal-velocity impact law: higher v_n shifts droplet impacts upward in modal frequency
    // and shifts energy from low-speed carbon roof thumps toward crisp high-speed windshield glass taps.
    const float SpeedPitchMul = 1.f + RA::DropPitchSpeedMaxBoost * NormalVelNorm;
    const float BaseFreqHz = bGT3
        ? (RA::DropGt3BaseHz + RA::DropGt3SpanHz * U0)
        : (RA::DropEvBaseHz + RA::DropEvSpanHz * U0);
    const float FreqHz = FMath::Min(BaseFreqHz * SpeedPitchMul, RA::DropMaxModalHz);
    const float TauS = bGT3
        ? (RA::DropGt3TauMinSec + RA::DropGt3TauSpanSec * U1)
        : (RA::DropEvTauMinSec + RA::DropEvTauSpanSec * U1);
    const float Decay = FMath::Exp(-Dt / TauS);
    const float W = 2.f * UE_PI * FreqHz * Dt;
    const float Amp = (RA::DropAmpBase + RA::DropAmpSpan * U2)
        * (RA::DropAmpRainBase + RA::DropAmpRainSpan * RainSmooth)
        * CabinWeight * BurstGainScale;

    OutOscX = Amp;
    OutOscY = 0.f;
    OutCosW = FMath::Cos(W) * Decay;
    OutSinW = FMath::Sin(W) * Decay;
    OutClickEnv = Amp * (bGT3 ? RA::DropClickGt3Scale : RA::DropClickEvScale) * (1.f + 0.35f * NormalVelNorm);

    const float HeavyChance = bGT3 ? RA::DropHeavyChanceGt3 : RA::DropHeavyChanceEv;
    if (Rng.NextUnit() < HeavyChance)
    {
        const float RoofBias = FMath::Lerp(RA::DropRoofBiasLowSpeed, RA::DropRoofBiasHighSpeed, NormalVelNorm);
        const float BodyHz = bGT3
            ? (RA::DropBodyGt3BaseHz + RA::DropBodyGt3SpanHz * Rng.NextUnit())
            : (RA::DropBodyEvBaseHz + RA::DropBodyEvSpanHz * Rng.NextUnit());
        const float BodyTauS = bGT3 ? RA::DropBodyGt3TauSec : RA::DropBodyEvTauSec;
        const float BodyDecay = FMath::Exp(-Dt / BodyTauS);
        const float BodyW = 2.f * UE_PI * BodyHz * Dt;
        OutBodyX = Amp * (bGT3 ? RA::DropBodyGt3Gain : RA::DropBodyEvGain) * RoofBias;
        OutBodyY = 0.f;
        OutBodyCosW = FMath::Cos(BodyW) * BodyDecay;
        OutBodySinW = FMath::Sin(BodyW) * BodyDecay;
    }
    else
    {
        OutBodyX = 0.f;
        OutBodyY = 0.f;
        OutBodyCosW = 0.f;
        OutBodySinW = 0.f;
    }
    bOutActive = true;
}
}

void FVoice::RenderRainAmbienceSubBlock(int32 Count, float TvCutStartGain, float TvCutEndGain, bool bApplyTvCutFlag)
{
    namespace RA = RainAcoustics;
    FRainAmbienceDsp& D = RainDsp;
    const float SubDt = Dt * float(Count);
    const bool bTvMode = (State.bTvBroadcast != 0u);
    const bool bGT3 = IsGt3IceProfile(State.Profile);
    // Audio 4.0 Wave 4.0A: Roof & Bumper exterior cameras have CabinRain == 0.0 (zero windshield drops / wheel-arch drum),
    // Hood has 0.65 (cowl bleed), Onboard has 1.0 (full enclosed cabin), Legacy mirrors State.Hood 1:1.
    const float CabinWeight = bTvMode ? 0.f : Unit(Persp.CabinRain);
    const float SpeedKph = FMath::Clamp(SafeFiniteRain(State.SpeedKph, 0.f), 0.f, RA::MaxSpeedKph);

    // =========================================================================
    // Audio 1.3 Pillar 3: Hood/Cockpit Underbody Carbon-Floor (160-320 Hz) &
    // Wheel-Arch Water Drum (280-950 Hz). Strictly zero-cost bypassed in Chase/TV
    // and on dry tracks (0.000 ms CPU, exact 0.0 output).
    // =========================================================================
    if (CabinWeight > RA::CabinActiveEpsilon && SpeedKph > RA::ArchDrumMinKph && State.Wheel.bValid)
    {
        const float DepthL = FMath::Max(
            FMath::Clamp(SafeFiniteRain(State.Wheel.WheelWaterDepthMm[0], 0.f), 0.f, 15.f),
            FMath::Clamp(SafeFiniteRain(State.Wheel.WheelWaterDepthMm[2], 0.f), 0.f, 15.f));
        const float DepthR = FMath::Max(
            FMath::Clamp(SafeFiniteRain(State.Wheel.WheelWaterDepthMm[1], 0.f), 0.f, 15.f),
            FMath::Clamp(SafeFiniteRain(State.Wheel.WheelWaterDepthMm[3], 0.f), 0.f, 15.f));
        const float WetL = 0.5f * (Unit(SafeFiniteRain(State.Wheel.WheelWetness[0], 0.f))
                                 + Unit(SafeFiniteRain(State.Wheel.WheelWetness[2], 0.f)));
        const float WetR = 0.5f * (Unit(SafeFiniteRain(State.Wheel.WheelWetness[1], 0.f))
                                 + Unit(SafeFiniteRain(State.Wheel.WheelWetness[3], 0.f)));
        const float ExciteL = FMath::Clamp(DepthL / RA::ArchDrumWaterRefMm + WetL * RA::ArchDrumWetFloorWeight, 0.f, 1.35f);
        const float ExciteR = FMath::Clamp(DepthR / RA::ArchDrumWaterRefMm + WetR * RA::ArchDrumWetFloorWeight, 0.f, 1.35f);

        if (ExciteL > RA::CabinActiveEpsilon || ExciteR > RA::CabinActiveEpsilon
            || D.ArchDrumEnvL > RA::SlotActiveEpsilon || D.ArchDrumEnvR > RA::SlotActiveEpsilon)
        {
            if (!D.bArchFiltersInit)
            {
                D.ArchDrumBpL.Tune(Rate, RA::ArchDrumBpHzL, RA::ArchDrumBpQ);
                D.ArchDrumBpR.Tune(Rate, RA::ArchDrumBpHzR, RA::ArchDrumBpQ);
                D.FloorDrumBpL.Tune(Rate, RA::FloorDrumBpHzL, RA::FloorDrumBpQ);
                D.FloorDrumBpR.Tune(Rate, RA::FloorDrumBpHzR, RA::FloorDrumBpQ);
                D.bArchFiltersInit = true;
            }
            const float SpdNormArch = FMath::Clamp((SpeedKph - RA::ArchDrumMinKph) / (RA::ArchDrumRefKph - RA::ArchDrumMinKph), 0.f, 1.35f);
            const float SpdSqArch = SpdNormArch * SpdNormArch;
            const float TargetDrumL = ExciteL * SpdSqArch * CabinWeight;
            const float TargetDrumR = ExciteR * SpdSqArch * CabinWeight;
            const float DrumCoef = ComputeRateEnvCoef(SubDt, RA::ArchDrumSmoothHz);
            D.ArchDrumEnvL += DrumCoef * (TargetDrumL - D.ArchDrumEnvL);
            D.ArchDrumEnvR += DrumCoef * (TargetDrumR - D.ArchDrumEnvR);

            if (D.ArchDrumEnvL > RA::SlotActiveEpsilon || D.ArchDrumEnvR > RA::SlotActiveEpsilon)
            {
                // 12 kHz control-rate grain modulation + lightweight wheel-arch BP & 1-pole carbon-floor drum.
                const float GrainCoef = ComputeOnePoleLpCoef(Rate * 0.25f, RA::ArchDrumGrainLpHz);
                const float FloorCoef = ComputeOnePoleLpCoef(Rate, RA::FloorDrumBpHzL);
                const float MatGain = bGT3 ? RA::ArchDrumGt3Gain : RA::ArchDrumEvGain;
                const float GainL = D.ArchDrumEnvL * MatGain;
                const float GainR = D.ArchDrumEnvR * MatGain;
                FAudioBusStrip& TireBus = Mixer.Bus(EAudioBus::TiresAndSurface);
                float* RESTRICT TireL = TireBus.BufL;
                float* RESTRICT TireR = TireBus.BufR;
                float GrainL = D.ArchDrumGrainLpL;
                float GrainR = D.ArchDrumGrainLpR;
                float FlLpL = D.FloorDrumBpL.Y1;
                float FlLpR = D.FloorDrumBpR.Y1;
                float PulseL = 0.55f + 0.90f * FMath::Clamp(GrainL * 2.2f, 0.f, 1.f);
                float PulseR = 0.55f + 0.90f * FMath::Clamp(GrainR * 2.2f, 0.f, 1.f);
                for (int32 I = 0; I < Count; ++I)
                {
                    const float NzL = D.Rng.NextSigned();
                    const float NzR = D.Rng.NextSigned();
                    if ((I & 3) == 0)
                    {
                        GrainL += GrainCoef * (FMath::Abs(NzL) - GrainL);
                        GrainR += GrainCoef * (FMath::Abs(NzR) - GrainR);
                        PulseL = 0.55f + 0.90f * FMath::Clamp(GrainL * 2.2f, 0.f, 1.f);
                        PulseR = 0.55f + 0.90f * FMath::Clamp(GrainR * 2.2f, 0.f, 1.f);
                    }
                    FlLpL += FloorCoef * (NzL - FlLpL);
                    FlLpR += FloorCoef * (NzR - FlLpR);
                    const float ArchL = D.ArchDrumBpL.Tick(NzL) * PulseL + FlLpL * 0.95f;
                    const float ArchR = D.ArchDrumBpR.Tick(NzR) * PulseR + FlLpR * 0.95f;
                    TireL[I] += ArchL * GainL;
                    TireR[I] += ArchR * GainR;
                }
                D.ArchDrumGrainLpL = GrainL;
                D.ArchDrumGrainLpR = GrainR;
                D.FloorDrumBpL.Y1 = FlLpL;
                D.FloorDrumBpR.Y1 = FlLpR;
            }
        }
    }
    else if (D.ArchDrumEnvL > 0.f || D.ArchDrumEnvR > 0.f)
    {
        const float DrumDecay = FMath::Exp(-SubDt * RA::ArchDrumSmoothHz);
        D.ArchDrumEnvL *= DrumDecay;
        D.ArchDrumEnvR *= DrumDecay;
        if (D.ArchDrumEnvL < RA::SlotActiveEpsilon) D.ArchDrumEnvL = 0.f;
        if (D.ArchDrumEnvR < RA::SlotActiveEpsilon) D.ArchDrumEnvR = 0.f;
    }

    const float TargetRain = Unit(SafeFiniteRain(State.RainIntensity, 0.f));

    // Ingest distant thunder trigger (monotonic EventId; strictly gated to wet/raining frames).
    if (State.ThunderEventId != 0u && State.ThunderEventId != D.Thunder.LastEventId)
    {
        D.Thunder.LastEventId = State.ThunderEventId;
        const float SafeIntensity = Unit(SafeFiniteRain(State.ThunderIntensity, 0.f));
        if (SafeIntensity > RA::ThunderMinIntensity && TargetRain > RA::ThunderMinRain)
        {
            const float SafePan = FMath::Clamp(SafeFiniteRain(State.ThunderPan, 0.f), -1.f, 1.f);
            const float PanAngle = (SafePan * 0.5f + 0.5f) * (0.5f * UE_PI);
            D.Thunder.bActive = true;
            D.Thunder.ElapsedS = 0.f;
            D.Thunder.DurationS = RA::ThunderDurBaseSec + RA::ThunderDurSpanSec * D.Rng.NextUnit();
            D.Thunder.Intensity = SafeIntensity;
            D.Thunder.GainL = FMath::Cos(PanAngle);
            D.Thunder.GainR = FMath::Sin(PanAngle);
            if (!D.Thunder.bCrackInit)
            {
                const float CrackCenterHz = 0.5f * (RA::ThunderCrackLoHz + RA::ThunderCrackHiHz);
                D.Thunder.CrackBpL.Tune(Rate, CrackCenterHz, 1.15f);
                D.Thunder.CrackBpR.Tune(Rate, CrackCenterHz * 1.07f, 1.15f);
                D.Thunder.bCrackInit = true;
            }
        }
    }

    // Exact dry bypass: 0.0f output, 0 RNG calls, 0.000 ms CPU overhead when dry.
    if (TargetRain <= RA::RainBypassEpsilon && D.RainSmooth <= RA::RainBypassEpsilon
        && !D.HasActiveDrops() && !D.HasActiveThunder())
    {
        D.RainSmooth = 0.f;
        return;
    }

    const float RainAlpha = ComputeTauEnvCoef(SubDt, RA::RainSmoothTauSec);
    D.RainSmooth += RainAlpha * (TargetRain - D.RainSmooth);
    if (TargetRain <= RA::RainBypassEpsilon && D.RainSmooth <= RA::RainBypassEpsilon)
    {
        D.RainSmooth = 0.f;
        if (!D.HasActiveDrops() && !D.HasActiveThunder())
        {
            return;
        }
    }

    const float TargetListenerOccl = Unit(SafeFiniteRain(State.ListenerRainOcclusion, 0.f));
    const float TargetEgoOccl = Unit(SafeFiniteRain(State.EgoRainOcclusion, 0.f));
    const float TargetWind = FMath::Clamp(SafeFiniteRain(State.RainWindSpeedMps, 0.f), 0.f, RA::MaxWindSpeedMps);
    const float TargetDraftSpray = Unit(SafeFiniteRain(State.DraftSprayExposure, 0.f));
    const float TargetWindGust = Unit(SafeFiniteRain(State.WindGustAlpha, 0.f));

    // Independent occlusion & Rain v2.1 telemetry smoothing.
    const float ListenerOcclAlpha = ComputeTauEnvCoef(SubDt, RA::ListenerOcclTauSec);
    const float EgoOcclAlpha = ComputeTauEnvCoef(SubDt, RA::EgoOcclTauSec);
    const float WindAlpha = ComputeTauEnvCoef(SubDt, RA::WindSmoothTauSec);
    const float DraftAlpha = ComputeTauEnvCoef(SubDt, RA::DraftSprayTauSec);
    const float GustAlpha = ComputeTauEnvCoef(SubDt, RA::WindGustTauSec);
    D.ListenerOcclSmooth += ListenerOcclAlpha * (TargetListenerOccl - D.ListenerOcclSmooth);
    D.EgoOcclSmooth += EgoOcclAlpha * (TargetEgoOccl - D.EgoOcclSmooth);
    D.WindSmooth += WindAlpha * (TargetWind - D.WindSmooth);
    D.DraftSpraySmooth += DraftAlpha * (TargetDraftSpray - D.DraftSpraySmooth);
    D.WindGustAlphaSmooth += GustAlpha * (TargetWindGust - D.WindGustAlphaSmooth);

    // Bridge-exit initial burst detector: exiting sheltered bridge triggers 120 ms dense windshield burst.
    if (D.PrevEgoOcclForBurst >= RA::BridgeExitOcclThreshold && TargetEgoOccl < RA::BridgeExitOcclThreshold * 0.5f)
    {
        D.BridgeExitBurstS = RA::BridgeExitBurstDurSec;
    }
    D.PrevEgoOcclForBurst = TargetEgoOccl;
    if (D.BridgeExitBurstS > 0.f)
    {
        D.BridgeExitBurstS = FMath::Max(0.f, D.BridgeExitBurstS - SubDt);
    }
    const float BurstFrac = Unit(D.BridgeExitBurstS / RA::BridgeExitBurstDurSec);

    const float FarWeight = bTvMode ? 1.f : Unit(Persp.ExteriorDist);
    const float SpeedMps = SpeedKph * RA::KphToMps;
    // Windshield normal impact velocity v_n = v_fall * cos(30 deg) + v_car * sin(30 deg).
    const float NormalVelMps = RA::RainTerminalFallMps * RA::WindshieldCosTheta + SpeedMps * RA::WindshieldSinTheta;
    const float NormalVelNorm = Unit((NormalVelMps - RA::NormalVelRefMps) / (RA::NormalVelHighMps - RA::NormalVelRefMps));
    const float SpeedNorm = Unit(SpeedKph / RA::RefSpeedKph);

    // Rain intensity curve: strictly monotonic across Drizzle (0.25) -> Steady (0.60) -> Downpour (1.0).
    const float RainCurve = FMath::Pow(FMath::Max(D.RainSmooth, 0.f), RA::RainIntensityExponent);

    // Automatic high-speed fatigue control (> 180 km/h).
    const float HighSpeedNorm = bTvMode ? 0.f : FMath::SmoothStep(RA::HighSpeedDuckStartKph, RA::HighSpeedDuckFullKph, SpeedKph);
    const float SpeedDuck = FMath::Lerp(1.f, RA::HighSpeedDuckMinGain, HighSpeedNorm);
    const float FatigueShelfDepth = RA::FatigueShelfMaxDepth * HighSpeedNorm;

    // 3D overhead bridge occlusion on exterior rain bed (-16 dB + 1.1 kHz LPF when sheltered).
    const float ListenerOcclGain = FMath::Pow(10.f, RA::ListenerOcclLogScale * D.ListenerOcclSmooth);

    // Organic wind-sway modulation coupled with Rain v2.1 WindGustAlpha.
    const float WindNorm = Unit(D.WindSmooth / RA::WindNormRefMps);
    const float GustCoef = ComputeRateEnvCoef(SubDt, 2.f * UE_PI * (RA::GustBaseHz + RA::GustWindHzSpan * WindNorm));
    D.WindGustLp1 += GustCoef * (D.Rng.NextSigned() - D.WindGustLp1);
    D.WindGustLp2 += GustCoef * (D.WindGustLp1 - D.WindGustLp2);
    const float GustSwell = 1.f + RA::WindGustBedBoost * D.WindGustAlphaSmooth;
    const float WindSwayL = (1.f + FMath::Clamp(D.WindGustLp2 * (RA::GustSwayBaseL + RA::GustSwayWindL * WindNorm), -RA::GustSwayClampL, RA::GustSwayClampL)) * GustSwell;
    const float WindSwayR = (1.f - FMath::Clamp(D.WindGustLp2 * (RA::GustSwayBaseR + RA::GustSwayWindR * WindNorm), -RA::GustSwayClampR, RA::GustSwayClampR)) * GustSwell;

    // Perspective & rainfall-intensity spectral sweep.
    const float BedHpHz = FMath::Lerp(RA::BedHpLightHz, RA::BedHpHeavyHz, D.RainSmooth);
    const float MistHpHz = FMath::Lerp(RA::MistHpLightHz, RA::MistHpHeavyHz, D.RainSmooth);
    const float OpenLpHz = FMath::Lerp(RA::OpenLpLightHz, RA::OpenLpHeavyHz, D.RainSmooth);
    const float CabinLpHz = bGT3 ? RA::CabinLpGt3Hz : RA::CabinLpEvHz;
    float TargetLpHz = FMath::Lerp(OpenLpHz, CabinLpHz, CabinWeight);
    TargetLpHz = FMath::Min(TargetLpHz, FMath::Lerp(OpenLpHz, RA::BridgeOcclLpHz, D.ListenerOcclSmooth));

    const float BedHpCoef = ComputeOnePoleLpCoef(Rate, BedHpHz);
    const float MistHpCoef = ComputeOnePoleLpCoef(Rate, MistHpHz);
    const float BedLpCoef = ComputeOnePoleLpCoef(Rate, TargetLpHz);
    const float FatigueLpCoef = ComputeOnePoleLpCoef(Rate, RA::FatigueShelfCutoffHz);

    const float BodyMix = FMath::Lerp(RA::BodyMixOpen, RA::BodyMixCabin, CabinWeight);
    const float MistMix = FMath::Lerp(RA::MistMixOpen, RA::MistMixCabin, CabinWeight) * (1.f - RA::MistOcclAtten * D.ListenerOcclSmooth);
    const float PerspectiveBedGain = FMath::Lerp(1.f, RA::BedFarScale, FarWeight) * FMath::Lerp(1.f, RA::BedCabinScale, CabinWeight);
    const float BedGain = RainCurve * RA::BedMasterGain * PerspectiveBedGain * ListenerOcclGain * SpeedDuck;

    // Bridge portal edge rain-curtain directional bleed (850 Hz LPF): peaks at bridge portal edge
    // (0 < EgoOccl < 1) and attenuates cleanly to faint distant curtain when deep under shelter (EgoOccl == 1).
    const float PortalEdgeWeight = 4.f * D.EgoOcclSmooth * (1.f - D.EgoOcclSmooth) + 0.08f * D.EgoOcclSmooth;
    const float PortalBleedGain = (D.EgoOcclSmooth > 0.05f)
        ? (RainCurve * RA::PortalBleedGain * PortalEdgeWeight * SpeedDuck) : 0.f;
    const float PortalLpCoef = (PortalBleedGain > RA::FilterActiveEpsilon)
        ? ComputeOnePoleLpCoef(Rate, RA::PortalBleedLpHz) : 0.f;

    // High-speed A-pillar / side-window rainflow slip + Rain v2.1 DraftSprayExposure mist surge (Hood only).
    const float DropExposure = 1.f - D.EgoOcclSmooth;
    const float APillarSpeedGate = (CabinWeight > RA::CabinActiveEpsilon)
        ? FMath::SmoothStep(RA::APillarFlowMinKph, RA::APillarFlowFullKph, SpeedKph) : 0.f;
    const float APillarGain = (APillarSpeedGate > RA::FilterActiveEpsilon || D.DraftSpraySmooth > RA::CabinActiveEpsilon)
        ? (CabinWeight * DropExposure * RainCurve
            * (RA::APillarBaseGain * APillarSpeedGate + RA::APillarDraftBoost * D.DraftSpraySmooth * (0.35f + 0.65f * SpeedNorm))
            * SpeedDuck)
        : 0.f;
    const float APillarHpCoef = (APillarGain > RA::FilterActiveEpsilon) ? ComputeOnePoleLpCoef(Rate, RA::APillarHpHz) : 0.f;
    const float APillarLpCoef = (APillarGain > RA::FilterActiveEpsilon) ? ComputeOnePoleLpCoef(Rate, RA::APillarLpHz) : 0.f;

    // Hood/Cockpit 4-slot per-side Poisson raindrop impacts (strictly 0 in Chase & TV!).
    const bool bAllowDrops = (CabinWeight > RA::CabinActiveEpsilon) && (D.RainSmooth > 1e-3f) && (DropExposure > RA::CabinActiveEpsilon);
    if (bAllowDrops)
    {
        const float BurstRateMul = 1.f + (RA::BridgeExitRateBoost - 1.f) * BurstFrac;
        const float BurstGainMul = 1.f + (RA::BridgeExitGainBoost - 1.f) * BurstFrac;
        const float DropsPerSec = (RA::DropRateBasePerSec + RA::DropRateRainSpanPerSec * D.RainSmooth) * D.RainSmooth
            * (1.f + RA::DropRateSpeedCoeff * NormalVelNorm + RA::DropRateWindCoeff * D.WindSmooth + RA::DropRateDraftBoost * D.DraftSpraySmooth)
            * DropExposure * BurstRateMul;
        const float SideProb = FMath::Clamp(0.5f * DropsPerSec * SubDt, 0.f, RA::DropSideProbMax);
        if (D.Rng.NextUnit() < SideProb)
        {
            FRainAmbienceDsp::FRainDropSlot& S = D.DropsL[D.NextDropSlotL];
            D.NextDropSlotL = (D.NextDropSlotL + 1) % FRainAmbienceDsp::DropsPerSide;
            TriggerRainDropSlot(D.Rng, Dt, bGT3, D.RainSmooth, CabinWeight, NormalVelNorm, BurstGainMul,
                S.OscX, S.OscY, S.CosW, S.SinW, S.ClickEnv,
                S.BodyX, S.BodyY, S.BodyCosW, S.BodySinW, S.bActive);
        }
        if (D.Rng.NextUnit() < SideProb)
        {
            FRainAmbienceDsp::FRainDropSlot& S = D.DropsR[D.NextDropSlotR];
            D.NextDropSlotR = (D.NextDropSlotR + 1) % FRainAmbienceDsp::DropsPerSide;
            TriggerRainDropSlot(D.Rng, Dt, bGT3, D.RainSmooth, CabinWeight, NormalVelNorm, BurstGainMul,
                S.OscX, S.OscY, S.CosW, S.SinW, S.ClickEnv,
                S.BodyX, S.BodyY, S.BodyCosW, S.BodySinW, S.bActive);
        }
    }

    const bool bAnyDropsActive = D.HasActiveDrops();
    const float ClickDecay = FMath::Exp(-Dt / RA::DropClickDecayTauSec);
    const float DropOutScale = (CabinWeight > RA::CabinActiveEpsilon)
        ? (DropExposure * FMath::Lerp(1.f, RA::DropHighSpeedAtten, HighSpeedNorm)) : 0.f;

    const bool bApplyTvCut = bApplyTvCutFlag && (TvCutStartGain < 0.9999f || TvCutEndGain < 0.9999f);
    const float InvN = 1.f / float(FMath::Max(Count, 1));
    const float TvStep = bApplyTvCut ? ((TvCutEndGain - TvCutStartGain) * InvN) : 0.f;
    float TvG = bApplyTvCut ? TvCutStartGain : 1.f;

    // Hoist active raindrop indices & scalar filter states out of the per-sample loop for XMM register residency.
    int32 ActiveL[FRainAmbienceDsp::DropsPerSide];
    int32 ActiveR[FRainAmbienceDsp::DropsPerSide];
    int32 NumActiveL = 0, NumActiveR = 0;
    if (bAnyDropsActive && DropOutScale > RA::FilterActiveEpsilon)
    {
        for (int32 K = 0; K < FRainAmbienceDsp::DropsPerSide; ++K)
        {
            if (D.DropsL[K].bActive) ActiveL[NumActiveL++] = K;
            if (D.DropsR[K].bActive) ActiveR[NumActiveR++] = K;
        }
    }
    const bool bRunDrops = (NumActiveL > 0 || NumActiveR > 0);
    const bool bRunFatigue = (FatigueShelfDepth > RA::FilterActiveEpsilon);
    const bool bRunPortal = (PortalBleedGain > RA::FilterActiveEpsilon);
    const bool bRunAPillar = (APillarGain > RA::FilterActiveEpsilon);
    const float BedGainL = BedGain * WindSwayL;
    const float BedGainR = BedGain * WindSwayR;

    float Pink0L = D.Pink0L, Pink1L = D.Pink1L, Pink2L = D.Pink2L;
    float Pink0R = D.Pink0R, Pink1R = D.Pink1R, Pink2R = D.Pink2R;
    float BedHpLpL = D.BedHpLpL, BedHpLpR = D.BedHpLpR;
    float MistHpLpL = D.MistHpLpL, MistHpLpR = D.MistHpLpR;
    float BedLp1L = D.BedLp1L, BedLp2L = D.BedLp2L;
    float BedLp1R = D.BedLp1R, BedLp2R = D.BedLp2R;
    float FatigueLpL = D.FatigueLpL, FatigueLpR = D.FatigueLpR;
    float PortalLpL = D.PortalBleedLpL, PortalLpR = D.PortalBleedLpR;
    float APillarHpL = D.APillarHpLpL, APillarHpR = D.APillarHpLpR;
    float APillarLpL = D.APillarLpL, APillarLpR = D.APillarLpR;

    FAudioBusStrip& AmbBus = Mixer.Bus(EAudioBus::AmbienceReverbBus);
    float* RESTRICT AmbL = AmbBus.BufL;
    float* RESTRICT AmbR = AmbBus.BufR;
    for (int32 I = 0; I < Count; ++I)
    {
        if (bApplyTvCut)
        {
            TvG += TvStep;
        }

        const float WL = D.Rng.NextSigned();
        const float WR = D.Rng.NextSigned();

        Pink0L = RA::PinkPole0 * Pink0L + WL * RA::PinkGain0;
        Pink1L = RA::PinkPole1 * Pink1L + WL * RA::PinkGain1;
        Pink2L = RA::PinkPole2 * Pink2L + WL * RA::PinkGain2;
        const float PinkL = (Pink0L + Pink1L + Pink2L + WL * RA::PinkWhiteDirectGain) * RA::PinkOutputScale;

        Pink0R = RA::PinkPole0 * Pink0R + WR * RA::PinkGain0;
        Pink1R = RA::PinkPole1 * Pink1R + WR * RA::PinkGain1;
        Pink2R = RA::PinkPole2 * Pink2R + WR * RA::PinkGain2;
        const float PinkR = (Pink0R + Pink1R + Pink2R + WR * RA::PinkWhiteDirectGain) * RA::PinkOutputScale;

        BedHpLpL += BedHpCoef * (PinkL - BedHpLpL);
        BedHpLpR += BedHpCoef * (PinkR - BedHpLpR);
        MistHpLpL += MistHpCoef * (WL - MistHpLpL);
        MistHpLpR += MistHpCoef * (WR - MistHpLpR);

        const float RawL = (PinkL - BedHpLpL) * BodyMix + (WL - MistHpLpL) * (RA::MistWhiteScale * MistMix);
        const float RawR = (PinkR - BedHpLpR) * BodyMix + (WR - MistHpLpR) * (RA::MistWhiteScale * MistMix);

        BedLp1L += BedLpCoef * (RawL - BedLp1L);
        BedLp2L += BedLpCoef * (BedLp1L - BedLp2L);
        BedLp1R += BedLpCoef * (RawR - BedLp1R);
        BedLp2R += BedLpCoef * (BedLp1R - BedLp2R);

        float BedL = BedLp2L;
        float BedR = BedLp2R;

        if (bRunFatigue)
        {
            FatigueLpL += FatigueLpCoef * (BedL - FatigueLpL);
            FatigueLpR += FatigueLpCoef * (BedR - FatigueLpR);
            BedL -= FatigueShelfDepth * (BedL - FatigueLpL);
            BedR -= FatigueShelfDepth * (BedR - FatigueLpR);
        }

        float OutL = BedL * BedGainL;
        float OutR = BedR * BedGainR;

        if (bRunPortal)
        {
            PortalLpL += PortalLpCoef * (PinkL - PortalLpL);
            PortalLpR += PortalLpCoef * (PinkR - PortalLpR);
            OutL += PortalLpL * PortalBleedGain;
            OutR += PortalLpR * PortalBleedGain;
        }

        if (bRunAPillar)
        {
            APillarHpL += APillarHpCoef * (WL - APillarHpL);
            APillarHpR += APillarHpCoef * (WR - APillarHpR);
            APillarLpL += APillarLpCoef * ((WL - APillarHpL) - APillarLpL);
            APillarLpR += APillarLpCoef * ((WR - APillarHpR) - APillarLpR);
            OutL += APillarLpL * APillarGain;
            OutR += APillarLpR * APillarGain;
        }

        // Active-only 4-slot per-side cabin raindrop modal oscillators (deactivation checked once per sub-block).
        if (bRunDrops)
        {
            float DropSumL = 0.f;
            float DropSumR = 0.f;
            for (int32 M = 0; M < NumActiveL; ++M)
            {
                FRainAmbienceDsp::FRainDropSlot& SL = D.DropsL[ActiveL[M]];
                const float NX = SL.CosW * SL.OscX - SL.SinW * SL.OscY;
                const float NY = SL.SinW * SL.OscX + SL.CosW * SL.OscY;
                SL.OscX = NX; SL.OscY = NY;
                const float BNX = SL.BodyCosW * SL.BodyX - SL.BodySinW * SL.BodyY;
                const float BNY = SL.BodySinW * SL.BodyX + SL.BodyCosW * SL.BodyY;
                SL.BodyX = BNX; SL.BodyY = BNY;
                DropSumL += NX + BNX + WL * SL.ClickEnv;
                SL.ClickEnv *= ClickDecay;
            }
            for (int32 M = 0; M < NumActiveR; ++M)
            {
                FRainAmbienceDsp::FRainDropSlot& SR = D.DropsR[ActiveR[M]];
                const float NX = SR.CosW * SR.OscX - SR.SinW * SR.OscY;
                const float NY = SR.SinW * SR.OscX + SR.CosW * SR.OscY;
                SR.OscX = NX; SR.OscY = NY;
                const float BNX = SR.BodyCosW * SR.BodyX - SR.BodySinW * SR.BodyY;
                const float BNY = SR.BodySinW * SR.BodyX + SR.BodyCosW * SR.BodyY;
                SR.BodyX = BNX; SR.BodyY = BNY;
                DropSumR += NX + BNX + WR * SR.ClickEnv;
                SR.ClickEnv *= ClickDecay;
            }
            OutL += (DropSumL * RA::DropStereoDirect + DropSumR * RA::DropStereoCross) * DropOutScale;
            OutR += (DropSumR * RA::DropStereoDirect + DropSumL * RA::DropStereoCross) * DropOutScale;
        }

        AmbL[I] += OutL * TvG;
        AmbR[I] += OutR * TvG;
    }

    D.Pink0L = Pink0L; D.Pink1L = Pink1L; D.Pink2L = Pink2L;
    D.Pink0R = Pink0R; D.Pink1R = Pink1R; D.Pink2R = Pink2R;
    D.BedHpLpL = BedHpLpL; D.BedHpLpR = BedHpLpR;
    D.MistHpLpL = MistHpLpL; D.MistHpLpR = MistHpLpR;
    D.BedLp1L = BedLp1L; D.BedLp2L = BedLp2L;
    D.BedLp1R = BedLp1R; D.BedLp2R = BedLp2R;
    D.FatigueLpL = FatigueLpL; D.FatigueLpR = FatigueLpR;
    D.PortalBleedLpL = PortalLpL; D.PortalBleedLpR = PortalLpR;
    D.APillarHpLpL = APillarHpL; D.APillarHpLpR = APillarHpR;
    D.APillarLpL = APillarLpL; D.APillarLpR = APillarLpR;

    if (bAnyDropsActive)
    {
        for (int32 K = 0; K < FRainAmbienceDsp::DropsPerSide; ++K)
        {
            FRainAmbienceDsp::FRainDropSlot& SL = D.DropsL[K];
            if (SL.bActive && (FMath::Abs(SL.OscX) + FMath::Abs(SL.OscY) + FMath::Abs(SL.BodyX) + FMath::Abs(SL.BodyY) + SL.ClickEnv < RA::SlotActiveEpsilon))
                SL.bActive = false;
            FRainAmbienceDsp::FRainDropSlot& SR = D.DropsR[K];
            if (SR.bActive && (FMath::Abs(SR.OscX) + FMath::Abs(SR.OscY) + FMath::Abs(SR.BodyX) + FMath::Abs(SR.BodyY) + SR.ClickEnv < RA::SlotActiveEpsilon))
                SR.bActive = false;
        }
    }

    // Distant procedural thunder roll with 180-520 Hz initial cloud crackle & send into AmbienceReverbBus 16384-sample delay ring.
    if (D.Thunder.bActive)
    {
        auto& Th = D.Thunder;
        const float SubLpCoef = ComputeOnePoleLpCoef(Rate, RA::ThunderSubLpHz);
        const float MidLpCoef = ComputeOnePoleLpCoef(Rate, RA::ThunderMidLpHz);
        const float ModCoef = ComputeOnePoleLpCoef(Rate, RA::ThunderModLpHz);
        const float ShelterAtten = FMath::Lerp(1.f, RA::ThunderOcclAtten, D.ListenerOcclSmooth)
            * FMath::Lerp(1.f, RA::ThunderCabinAtten, CabinWeight);
        const float MasterThunderGain = Th.Intensity * RA::ThunderMasterGain * ShelterAtten * SpeedDuck;

        const float ZoneRevAdd = (State.SpatialZone == ESpatialZoneKind::UnderpassBridge)
            ? RA::ThunderReverbUnderpassAdd
            : ((State.SpatialZone == ESpatialZoneKind::ForestCorridor) ? RA::ThunderReverbForestAdd : 0.f);
        const float ThunderRevSend = (RA::ThunderReverbSendBase + ZoneRevAdd)
            * (AmbBus.bMuted ? 0.f : FMath::Max(AmbBus.Fader, 0.f));
        float* RevSendBufL = (ThunderRevSend > RA::FilterActiveEpsilon) ? Mixer.GetReverbSendBufferL() : nullptr;
        float* RevSendBufR = (ThunderRevSend > RA::FilterActiveEpsilon) ? Mixer.GetReverbSendBufferR() : nullptr;

        float ThTvG = bApplyTvCut ? TvCutStartGain : 1.f;
        for (int32 I = 0; I < Count; ++I)
        {
            if (bApplyTvCut)
            {
                ThTvG += TvStep;
            }
            Th.ElapsedS += Dt;
            const float U = Th.ElapsedS / FMath::Max(Th.DurationS, 0.5f);
            if (U >= 1.f)
            {
                Th.bActive = false;
                break;
            }

            const float Attack = FMath::SmoothStep(0.f, RA::ThunderAttackFrac, U);
            const float Decay = FMath::Pow(1.f - U, RA::ThunderDecayExp);
            Th.RumbleMod1 += ModCoef * (D.Rng.NextUnit() - Th.RumbleMod1);
            Th.RumbleMod2 += ModCoef * (Th.RumbleMod1 - Th.RumbleMod2);
            const float RollWave = RA::ThunderRollBase + RA::ThunderRollSpan * FMath::Clamp(Th.RumbleMod2, 0.f, 1.f);
            const float Env = Attack * Decay * RollWave * MasterThunderGain;
            const float CrackEnv = FMath::Exp(-Th.ElapsedS / RA::ThunderCrackDecaySec) * Attack * MasterThunderGain * RA::ThunderCrackGain;

            const float NL = D.Rng.NextSigned();
            const float NR = D.Rng.NextSigned();
            Th.SubLp1L += SubLpCoef * (NL - Th.SubLp1L);
            Th.SubLp2L += SubLpCoef * (Th.SubLp1L - Th.SubLp2L);
            Th.SubLp1R += SubLpCoef * (NR - Th.SubLp1R);
            Th.SubLp2R += SubLpCoef * (Th.SubLp1R - Th.SubLp2R);

            Th.MidLpL += MidLpCoef * (NL - Th.MidLpL);
            Th.MidLpR += MidLpCoef * (NR - Th.MidLpR);

            const float CrackL = Th.CrackBpL.Tick(NL) * CrackEnv;
            const float CrackR = Th.CrackBpR.Tick(NR) * CrackEnv;
            const float SigL = (Th.SubLp2L * RA::ThunderSubWeight + (Th.MidLpL - Th.SubLp2L) * RA::ThunderMidWeight) * Env + CrackL;
            const float SigR = (Th.SubLp2R * RA::ThunderSubWeight + (Th.MidLpR - Th.SubLp2R) * RA::ThunderMidWeight) * Env + CrackR;

            const float DryL = SigL * (RA::ThunderPanBase + RA::ThunderPanSpan * Th.GainL) * ThTvG;
            const float DryR = SigR * (RA::ThunderPanBase + RA::ThunderPanSpan * Th.GainR) * ThTvG;
            AmbBus.BufL[I] += DryL;
            AmbBus.BufR[I] += DryR;
            if (RevSendBufL && RevSendBufR)
            {
                RevSendBufL[I] += DryL * ThunderRevSend;
                RevSendBufR[I] += DryR * ThunderRevSend;
            }
        }
    }
}

void FVoice::RenderCircuitAmbienceStemSubBlock(int32 Count, float TvCutStartGain, float TvCutEndGain, bool bApplyTvCutFlag)
{
    namespace CA = CircuitAmbienceAcoustics;
    FCircuitAmbienceDsp& D = CircuitAmbDsp;

    const ECircuitAcousticId CircuitId = State.CircuitAcousticId;
    if (CircuitId == ECircuitAcousticId::Generic)
    {
        if (D.GainSmooth > CA::BypassEpsilon)
        {
            D.GainSmooth = 0.f;
            D.EncLpL = D.EncLpR = 0.f;
        }
        D.ActiveCircuit = ECircuitAcousticId::Generic;
        D.LastEffectiveGain = 0.f;
        D.LastEnclosureLpHz = CA::OpenAirLpHz;
        return;
    }

    const FSample* Stem = nullptr;
    switch (CircuitId)
    {
    case ECircuitAcousticId::SilverstoneAirfield: Stem = &Bank->AmbienceSilverstone; break;
    case ECircuitAcousticId::SpaArdennesValley:   Stem = &Bank->AmbienceSpa;         break;
    case ECircuitAcousticId::SuzukaCoastalBowl:   Stem = &Bank->AmbienceSuzuka;      break;
    case ECircuitAcousticId::MonzaRoyalPark:      Stem = &Bank->AmbienceMonza;       break;
    default:                                      Stem = nullptr;                     break;
    }
    if (!Stem || !Stem->bLoaded || Stem->NumFrames < 16)
    {
        D.LastEffectiveGain = 0.f;
        return;
    }

    if (D.ActiveCircuit != CircuitId)
    {
        D.ActiveCircuit = CircuitId;
        // Wrap cursor cleanly into new stem bounds & let GainSmooth ramp click-free.
        D.StemPos = FMath::Fmod(FMath::Max(D.StemPos, 0.0), double(Stem->NumFrames));
        D.EncLpL = 0.f;
        D.EncLpR = 0.f;
    }

    const float SubDt = Dt * float(Count);
    const bool bTvMode = (State.bTvBroadcast != 0u);
    const float SpeedKph = FMath::Clamp(SafeFiniteRain(State.SpeedKph, 0.f), 0.f, 380.f);

    // 1) Grid hold vs driving speed: crystal clear on standing-start grid hold, recedes smoothly at race speed
    //    unless TV broadcast / Far chase / Grandstand / Pack / Weather lifts it.
    const float GridHold = 1.f - FMath::SmoothStep(CA::GridFadeStartKph, CA::GridFadeEndKph, SpeedKph);
    const float SpeedBase = FMath::Lerp(CA::DriveAirFloorGain, CA::GridHoldBaseGain, GridHold);

    // 2) Exterior open-mic exposure (TV broadcast cameras & Far chase stay immersed in the circuit ambience).
    const float OpenMicLift = bTvMode
        ? CA::TvBroadcastGain
        : (CA::FarChaseGain * Unit(Persp.ExteriorDist));

    // 3) Pack proximity & grandstand crowd excitation (replaces/augments purely procedural crowd noise).
    float PackProx = 0.f;
    const int32 RivalN = FMath::Clamp(int32(State.NumRivals), 0, MaxRivals);
    if (RivalN > 0)
    {
        float MinDistM = CA::PackNearRefDistM;
        for (int32 R = 0; R < RivalN; ++R)
        {
            const float DM = FMath::IsFinite(State.RivalSlots[R].DistanceM) ? State.RivalSlots[R].DistanceM : CA::PackNearRefDistM;
            MinDistM = FMath::Min(MinDistM, DM);
        }
        PackProx = Unit(1.f - MinDistM / CA::PackNearRefDistM);
    }
    if (State.DistantPackBed.CarCount > 0u && State.DistantPackBed.Energy > 0.01f)
    {
        PackProx = FMath::Max(PackProx, Unit(State.DistantPackBed.Energy * 0.45f));
    }
    const float CrowdExcite = Unit(SafeFiniteRain(State.GrandstandCrowdExcite, 0.f));
    const float GrandstandW = Unit(SafeFiniteRain(State.ZoneGrandstandWeight, 0.f));
    const float CrowdPackLift = CA::GrandstandCrowdGain * CrowdExcite
        + CA::PackProximityGain * PackProx * (0.40f + 0.60f * FMath::Max(GrandstandW, GridHold));

    // 4) Weather / rain / storm wind modulation.
    const float RainAmt = Unit(SafeFiniteRain(State.RainIntensity, 0.f));
    const float WindMps = FMath::Clamp(SafeFiniteRain(State.RainWindSpeedMps, 0.f), 0.f, 30.f);
    const float GustAmt = Unit(SafeFiniteRain(State.WindGustAlpha, 0.f));
    const float WeatherLift = (CA::RainWeatherGain * RainAmt + CA::WindWeatherGain * Unit(WindMps / CA::WindWeatherRefMps))
        * (1.f + CA::GustModDepth * GustAmt);

    // 5) Cabin enclosure muffling (PerspectiveWeights.Enclosure: 0.0 on Close/Far/Roof/Bumper/TV -> clear,
    //    0.65 on Hood -> moderate cowl bleed, 1.0 on Onboard -> muffled behind carbon windscreen).
    const float Enclosure = bTvMode ? 0.f : Unit(Persp.Enclosure);
    const float EnclosureAtten = FMath::Lerp(1.f, CA::CabinEnclosureAttenScale, Enclosure);
    const float ShelterAtten = 1.f - CA::BridgeShelterAtten * Unit(SafeFiniteRain(State.ListenerRainOcclusion, 0.f));

    const float TargetGain = FMath::Clamp(
        (SpeedBase + OpenMicLift + CrowdPackLift + WeatherLift) * EnclosureAtten * ShelterAtten,
        0.f, CA::MaxStemGain);

    const float PrevGain = D.GainSmooth;
    D.GainSmooth += ComputeRateEnvCoef(SubDt, CA::GainSmoothRateHz) * (TargetGain - D.GainSmooth);
    if (TargetGain < CA::BypassEpsilon && D.GainSmooth < CA::BypassEpsilon)
    {
        D.GainSmooth = 0.f;
        D.LastEffectiveGain = 0.f;
        return;
    }

    const float EncLpHz = FMath::Lerp(CA::OpenAirLpHz, CA::CabinEnclosureLpHz, Enclosure);
    const float WeatherLpHz = FMath::Lerp(CA::OpenAirLpHz, CA::RainToneDarkenLpHz, RainAmt);
    const float EffLpHz = FMath::Min(EncLpHz, WeatherLpHz);
    const bool bApplyLp = (EffLpHz < CA::OpenAirLpHz - 100.f);
    const float LpCoef = bApplyLp ? ComputeOnePoleLpCoef(Rate, EffLpHz) : 1.f;
    D.LastEffectiveGain = D.GainSmooth;
    D.LastEnclosureLpHz = EffLpHz;

    const double Step = double(Stem->SampleRate) / double(FMath::Max(Rate, 8000.f));
    const float InvN = 1.f / float(FMath::Max(Count, 1));
    const float GainStep = (D.GainSmooth - PrevGain) * InvN;
    float CurGain = PrevGain;

    const bool bApplyTvCut = bApplyTvCutFlag && (TvCutStartGain < 0.9999f || TvCutEndGain < 0.9999f);
    const float TvStep = bApplyTvCut ? ((TvCutEndGain - TvCutStartGain) * InvN) : 0.f;
    float TvG = bApplyTvCut ? TvCutStartGain : 1.f;

    FAudioBusStrip& AmbBus = Mixer.Bus(EAudioBus::AmbienceReverbBus);
    float* RESTRICT AmbL = AmbBus.BufL;
    float* RESTRICT AmbR = AmbBus.BufR;
    float LpL = D.EncLpL;
    float LpR = D.EncLpR;

    const bool bDirect48k = (FMath::Abs(Step - 1.0) < 1e-6) && (Stem->NumFrames > 0);
    if (bDirect48k)
    {
        int32 IntPos = int32(D.StemPos) % Stem->NumFrames;
        if (IntPos < 0) IntPos += Stem->NumFrames;
        const float* RESTRICT StemL = Stem->Left.GetData();
        const float* RESTRICT StemR = Stem->Right.GetData();
        const int32 NumF = Stem->NumFrames;
        for (int32 I = 0; I < Count; ++I)
        {
            CurGain += GainStep;
            if (bApplyTvCut) TvG += TvStep;

            float SL = StemL[IntPos];
            float SR = StemR[IntPos];
            if (++IntPos >= NumF) IntPos = 0;
            if (bApplyLp)
            {
                LpL += LpCoef * (SL - LpL);
                LpR += LpCoef * (SR - LpR);
                SL = LpL;
                SR = LpR;
            }
            else
            {
                LpL = SL;
                LpR = SR;
            }

            const float G = CurGain * TvG;
            AmbL[I] += SL * G;
            AmbR[I] += SR * G;
        }
        D.StemPos = double(IntPos);
    }
    else
    {
        for (int32 I = 0; I < Count; ++I)
        {
            CurGain += GainStep;
            if (bApplyTvCut) TvG += TvStep;

            float SL = 0.f, SR = 0.f;
            SampleLoopLinearStereo(*Stem, D.StemPos, Step, SL, SR);
            if (bApplyLp)
            {
                LpL += LpCoef * (SL - LpL);
                LpR += LpCoef * (SR - LpR);
                SL = LpL;
                SR = LpR;
            }
            else
            {
                LpL = SL;
                LpR = SR;
            }

            const float G = CurGain * TvG;
            AmbL[I] += SL * G;
            AmbR[I] += SR * G;
        }
    }

    D.EncLpL = LpL;
    D.EncLpR = LpR;
}
}
