#include "TourSound.h"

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
    const float U0 = Rng.NextUnit();
    const float U1 = Rng.NextUnit();
    const float U2 = Rng.NextUnit();

    // Differentiate GT3 stripped carbon cabin (crisp 260 Hz carbon roof thump + bright 1.5-3.2 kHz glass/polycarbonate tap)
    // vs SU7 Ultra acoustic laminated glass (damped ~1.8 kHz glass tick + soft insulated roof resonance).
    const float FreqHz = bGT3
        ? (1500.f + 1700.f * U0)
        : (1400.f + 850.f * U0);
    const float TauS = bGT3
        ? (0.0018f + 0.0024f * U1)
        : (0.0014f + 0.0016f * U1);
    const float Decay = FMath::Exp(-Dt / TauS);
    const float W = 2.f * UE_PI * FreqHz * Dt;
    const float Amp = (0.048f + 0.082f * U2) * (0.62f + 0.38f * RainSmooth) * CabinWeight;

    OutOscX = Amp;
    OutOscY = 0.f;
    OutCosW = FMath::Cos(W) * Decay;
    OutSinW = FMath::Sin(W) * Decay;
    OutClickEnv = Amp * (bGT3 ? 0.85f : 0.55f);

    const float HeavyChance = bGT3 ? 0.48f : 0.25f;
    if (Rng.NextUnit() < HeavyChance)
    {
        const float BodyHz = bGT3
            ? (235.f + 55.f * Rng.NextUnit())   // ~260 Hz crisp GT3 carbon roof resonance
            : (190.f + 45.f * Rng.NextUnit());  // softer insulated SU7 roof
        const float BodyTauS = bGT3 ? 0.0075f : 0.0045f;
        const float BodyDecay = FMath::Exp(-Dt / BodyTauS);
        const float BodyW = 2.f * UE_PI * BodyHz * Dt;
        OutBodyX = Amp * (bGT3 ? 0.62f : 0.26f);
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
    FRainAmbienceDsp& D = RainDsp;
    const float TargetRain = Unit(SafeFiniteRain(State.RainIntensity, 0.f));

    // Ingest distant thunder trigger (monotonic EventId; strictly gated to wet/raining frames).
    if (State.ThunderEventId != 0u && State.ThunderEventId != D.Thunder.LastEventId)
    {
        D.Thunder.LastEventId = State.ThunderEventId;
        const float SafeIntensity = Unit(SafeFiniteRain(State.ThunderIntensity, 0.f));
        if (SafeIntensity > 0.02f && TargetRain > 0.10f)
        {
            const float SafePan = FMath::Clamp(SafeFiniteRain(State.ThunderPan, 0.f), -1.f, 1.f);
            const float PanAngle = (SafePan * 0.5f + 0.5f) * (0.5f * UE_PI);
            D.Thunder.bActive = true;
            D.Thunder.ElapsedS = 0.f;
            D.Thunder.DurationS = 3.2f + 1.6f * D.Rng.NextUnit();
            D.Thunder.Intensity = SafeIntensity;
            D.Thunder.GainL = FMath::Cos(PanAngle);
            D.Thunder.GainR = FMath::Sin(PanAngle);
        }
    }

    // Exact dry bypass: 0.0f output, 0 RNG calls, 0.000 ms CPU overhead when dry.
    if (TargetRain <= 1e-4f && D.RainSmooth <= 1e-4f && !D.HasActiveDrops() && !D.HasActiveThunder())
    {
        D.RainSmooth = 0.f;
        return;
    }

    const float SubDt = Dt * float(Count);
    const float RainAlpha = 1.f - FMath::Exp(-SubDt / 0.060f);
    D.RainSmooth += RainAlpha * (TargetRain - D.RainSmooth);
    if (TargetRain <= 1e-4f && D.RainSmooth <= 1e-4f)
    {
        D.RainSmooth = 0.f;
        if (!D.HasActiveDrops() && !D.HasActiveThunder())
        {
            return;
        }
    }

    const float TargetListenerOccl = Unit(SafeFiniteRain(State.ListenerRainOcclusion, 0.f));
    const float TargetEgoOccl = Unit(SafeFiniteRain(State.EgoRainOcclusion, 0.f));
    const float TargetWind = FMath::Clamp(SafeFiniteRain(State.RainWindSpeedMps, 0.f), 0.f, 30.f);

    // Independent 3-way occlusion smoothing:
    // - ListenerRainOcclusion (~22 ms tau -> >98% settled within 100 ms under Monza Sopraelevata / Suzuka bridge)
    // - EgoRainOcclusion (~10 ms tau -> mutes cabin roof/glass drops within 35 ms)
    const float ListenerOcclAlpha = 1.f - FMath::Exp(-SubDt / 0.022f);
    const float EgoOcclAlpha = 1.f - FMath::Exp(-SubDt / 0.010f);
    const float WindAlpha = 1.f - FMath::Exp(-SubDt / 0.120f);
    D.ListenerOcclSmooth += ListenerOcclAlpha * (TargetListenerOccl - D.ListenerOcclSmooth);
    D.EgoOcclSmooth += EgoOcclAlpha * (TargetEgoOccl - D.EgoOcclSmooth);
    D.WindSmooth += WindAlpha * (TargetWind - D.WindSmooth);

    const bool bTvMode = (State.bTvBroadcast != 0u);
    const bool bGT3 = IsGt3IceProfile(State.Profile);
    const float CabinWeight = bTvMode ? 0.f : Unit(State.Hood);
    const float FarWeight = bTvMode ? 1.f : Unit(State.Far);
    const float SpeedKph = FMath::Clamp(SafeFiniteRain(State.SpeedKph, 0.f), 0.f, 380.f);
    const float SpeedNorm = Unit(SpeedKph / 350.f);

    // Rain intensity curve: strictly monotonic across Drizzle (0.25) -> Steady (0.60) -> Downpour (1.0).
    const float RainCurve = FMath::Pow(FMath::Max(D.RainSmooth, 0.f), 0.85f);

    // Automatic high-speed fatigue control (> 180 km/h):
    // - Ducks rain bed -2.5..-4.5 dB on long straights (Monza/Spa) to preserve engine/tires headroom & MasterLimiter >= 0.65.
    // - Pulls down > 6.5 kHz high-frequency shelf to eliminate broadband ear fatigue.
    const float HighSpeedNorm = bTvMode ? 0.f : FMath::SmoothStep(180.f, 320.f, SpeedKph);
    const float SpeedDuck = FMath::Lerp(1.f, 0.595f, HighSpeedNorm); // up to -4.5 dB at 320 km/h
    const float FatigueShelfDepth = 0.58f * HighSpeedNorm;

    // 3D overhead bridge occlusion on exterior rain bed:
    // Smooth -16 dB attenuation + 1.1 kHz LPF when listener is sheltered beneath bridge soffit.
    const float ListenerOcclGain = FMath::Pow(10.f, -0.80f * D.ListenerOcclSmooth); // 10^(-16/20) = 0.1585

    // Organic wind-sway modulation (zero periodic sine LFOs; uses isolated RainDsp.Rng).
    const float WindNorm = Unit(D.WindSmooth / 24.f);
    const float GustCoef = 1.f - FMath::Exp(-2.f * UE_PI * (0.45f + 0.35f * WindNorm) * SubDt);
    D.WindGustLp1 += GustCoef * (D.Rng.NextSigned() - D.WindGustLp1);
    D.WindGustLp2 += GustCoef * (D.WindGustLp1 - D.WindGustLp2);
    const float WindSwayL = 1.f + FMath::Clamp(D.WindGustLp2 * (0.35f + 0.90f * WindNorm), -0.14f, 0.14f);
    const float WindSwayR = 1.f - FMath::Clamp(D.WindGustLp2 * (0.28f + 0.72f * WindNorm), -0.12f, 0.12f);

    // Perspective & rainfall-intensity spectral sweep:
    // - Open Chase/TV: rich pink body (170-420 Hz HP) + crisp rain-sheet droplet mist (1.65-2.2 kHz HP -> 9.5 kHz LP) -> centroid > 3.5 kHz.
    // - Hood/Cockpit: windshield/roof 2-pole LPF (2.4-2.8 kHz) + attenuated upper mist -> centroid < 2.8 kHz, letting crisp roof/glass drops shine.
    const float BedHpHz = FMath::Lerp(420.f, 175.f, D.RainSmooth);
    const float MistHpHz = FMath::Lerp(2350.f, 1700.f, D.RainSmooth);
    const float OpenLpHz = FMath::Lerp(8600.f, 9600.f, D.RainSmooth);
    const float CabinLpHz = bGT3 ? 2750.f : 2350.f;
    float TargetLpHz = FMath::Lerp(OpenLpHz, CabinLpHz, CabinWeight);
    TargetLpHz = FMath::Min(TargetLpHz, FMath::Lerp(OpenLpHz, 1100.f, D.ListenerOcclSmooth));

    const float BedHpCoef = 1.f - FMath::Exp(-2.f * UE_PI * BedHpHz * Dt);
    const float MistHpCoef = 1.f - FMath::Exp(-2.f * UE_PI * MistHpHz * Dt);
    const float BedLpCoef = 1.f - FMath::Exp(-2.f * UE_PI * TargetLpHz * Dt);
    const float FatigueLpCoef = 1.f - FMath::Exp(-2.f * UE_PI * 6500.f * Dt);

    const float BodyMix = FMath::Lerp(0.40f, 0.88f, CabinWeight);
    const float MistMix = FMath::Lerp(1.18f, 0.16f, CabinWeight) * (1.f - 0.78f * D.ListenerOcclSmooth);
    const float PerspectiveBedGain = FMath::Lerp(1.00f, 1.12f, FarWeight) * FMath::Lerp(1.00f, 0.78f, CabinWeight);
    const float BedGain = RainCurve * 0.44f * PerspectiveBedGain * ListenerOcclGain * SpeedDuck;

    // Hood/Cockpit Poisson raindrop impacts (strictly 0 in Chase & TV!).
    const float DropExposure = 1.f - D.EgoOcclSmooth;
    const bool bAllowDrops = (CabinWeight > 0.01f) && (D.RainSmooth > 1e-3f) && (DropExposure > 0.01f);
    if (bAllowDrops)
    {
        // 8-85 drops/s * RainIntensity * (1 - EgoRainOcclusion), scaled gently by speed & wind.
        const float DropsPerSec = (8.f + 77.f * D.RainSmooth) * D.RainSmooth
            * (1.f + 0.30f * SpeedNorm + 0.018f * D.WindSmooth) * DropExposure;
        const float SideProb = FMath::Clamp(0.5f * DropsPerSec * SubDt, 0.f, 0.45f);
        if (D.Rng.NextUnit() < SideProb)
        {
            FRainAmbienceDsp::FRainDropSlot& S = D.DropsL[D.NextDropSlotL];
            D.NextDropSlotL = (D.NextDropSlotL + 1) % FRainAmbienceDsp::DropsPerSide;
            TriggerRainDropSlot(D.Rng, Dt, bGT3, D.RainSmooth, CabinWeight,
                S.OscX, S.OscY, S.CosW, S.SinW, S.ClickEnv,
                S.BodyX, S.BodyY, S.BodyCosW, S.BodySinW, S.bActive);
        }
        if (D.Rng.NextUnit() < SideProb)
        {
            FRainAmbienceDsp::FRainDropSlot& S = D.DropsR[D.NextDropSlotR];
            D.NextDropSlotR = (D.NextDropSlotR + 1) % FRainAmbienceDsp::DropsPerSide;
            TriggerRainDropSlot(D.Rng, Dt, bGT3, D.RainSmooth, CabinWeight,
                S.OscX, S.OscY, S.CosW, S.SinW, S.ClickEnv,
                S.BodyX, S.BodyY, S.BodyCosW, S.BodySinW, S.bActive);
        }
    }

    const bool bAnyDropsActive = D.HasActiveDrops();
    const float ClickDecay = FMath::Exp(-Dt / 0.00045f);
    const float DropOutScale = (CabinWeight > 0.01f) ? (DropExposure * FMath::Lerp(1.f, 0.72f, HighSpeedNorm)) : 0.f;

    // Apply symmetric 12 ms TV cut fade to the rain bed when in TV broadcast mode (or Ego muted).
    const bool bApplyTvCut = bApplyTvCutFlag && (TvCutStartGain < 0.9999f || TvCutEndGain < 0.9999f);
    const float InvN = 1.f / float(FMath::Max(Count, 1));
    const float TvStep = bApplyTvCut ? ((TvCutEndGain - TvCutStartGain) * InvN) : 0.f;
    float TvG = bApplyTvCut ? TvCutStartGain : 1.f;

    FAudioBusStrip& AmbBus = Mixer.Bus(EAudioBus::AmbienceReverbBus);
    for (int32 I = 0; I < Count; ++I)
    {
        if (bApplyTvCut)
        {
            TvG += TvStep;
        }

        // Decorrelated L/R 3-state Paul Kellet pink noise approximation (isolated RainDsp.Rng).
        const float WL = D.Rng.NextSigned();
        const float WR = D.Rng.NextSigned();

        D.Pink0L = 0.99765f * D.Pink0L + WL * 0.0990460f;
        D.Pink1L = 0.96300f * D.Pink1L + WL * 0.2965164f;
        D.Pink2L = 0.57000f * D.Pink2L + WL * 1.0526913f;
        const float PinkL = (D.Pink0L + D.Pink1L + D.Pink2L + WL * 0.1848f) * 0.14f;

        D.Pink0R = 0.99765f * D.Pink0R + WR * 0.0990460f;
        D.Pink1R = 0.96300f * D.Pink1R + WR * 0.2965164f;
        D.Pink2R = 0.57000f * D.Pink2R + WR * 1.0526913f;
        const float PinkR = (D.Pink0R + D.Pink1R + D.Pink2R + WR * 0.1848f) * 0.14f;

        D.BedHpLpL += BedHpCoef * (PinkL - D.BedHpLpL);
        D.BedHpLpR += BedHpCoef * (PinkR - D.BedHpLpR);
        const float BodyL = PinkL - D.BedHpLpL;
        const float BodyR = PinkR - D.BedHpLpR;

        D.MistHpLpL += MistHpCoef * (WL - D.MistHpLpL);
        D.MistHpLpR += MistHpCoef * (WR - D.MistHpLpR);
        const float MistL = (WL - D.MistHpLpL) * 0.26f;
        const float MistR = (WR - D.MistHpLpR) * 0.26f;

        const float RawL = BodyL * BodyMix + MistL * MistMix;
        const float RawR = BodyR * BodyMix + MistR * MistMix;

        // 2-pole cascaded LPF (open rain 9.5 kHz / Hood windshield 2.4-2.8 kHz / bridge occlusion 1.1 kHz).
        D.BedLp1L += BedLpCoef * (RawL - D.BedLp1L);
        D.BedLp2L += BedLpCoef * (D.BedLp1L - D.BedLp2L);
        D.BedLp1R += BedLpCoef * (RawR - D.BedLp1R);
        D.BedLp2R += BedLpCoef * (D.BedLp1R - D.BedLp2R);

        float BedL = D.BedLp2L;
        float BedR = D.BedLp2R;

        // > 6.5 kHz high-speed fatigue shelf.
        if (FatigueShelfDepth > 1e-4f)
        {
            D.FatigueLpL += FatigueLpCoef * (BedL - D.FatigueLpL);
            D.FatigueLpR += FatigueLpCoef * (BedR - D.FatigueLpR);
            BedL -= FatigueShelfDepth * (BedL - D.FatigueLpL);
            BedR -= FatigueShelfDepth * (BedR - D.FatigueLpR);
        }

        float OutL = BedL * BedGain * WindSwayL;
        float OutR = BedR * BedGain * WindSwayR;

        // Cabin raindrop modal oscillators (zero in Chase/TV; mutes smoothly under bridges via DropOutScale).
        if (bAnyDropsActive)
        {
            float DropSumL = 0.f;
            float DropSumR = 0.f;
            for (int32 K = 0; K < FRainAmbienceDsp::DropsPerSide; ++K)
            {
                FRainAmbienceDsp::FRainDropSlot& SL = D.DropsL[K];
                if (SL.bActive)
                {
                    const float NX = SL.CosW * SL.OscX - SL.SinW * SL.OscY;
                    const float NY = SL.SinW * SL.OscX + SL.CosW * SL.OscY;
                    SL.OscX = NX;
                    SL.OscY = NY;
                    const float BNX = SL.BodyCosW * SL.BodyX - SL.BodySinW * SL.BodyY;
                    const float BNY = SL.BodySinW * SL.BodyX + SL.BodyCosW * SL.BodyY;
                    SL.BodyX = BNX;
                    SL.BodyY = BNY;
                    DropSumL += SL.OscX + SL.BodyX + WL * SL.ClickEnv;
                    SL.ClickEnv *= ClickDecay;
                    if (FMath::Abs(SL.OscX) + FMath::Abs(SL.OscY) + FMath::Abs(SL.BodyX) + FMath::Abs(SL.BodyY) + SL.ClickEnv < 1e-5f)
                    {
                        SL.bActive = false;
                    }
                }
                FRainAmbienceDsp::FRainDropSlot& SR = D.DropsR[K];
                if (SR.bActive)
                {
                    const float NX = SR.CosW * SR.OscX - SR.SinW * SR.OscY;
                    const float NY = SR.SinW * SR.OscX + SR.CosW * SR.OscY;
                    SR.OscX = NX;
                    SR.OscY = NY;
                    const float BNX = SR.BodyCosW * SR.BodyX - SR.BodySinW * SR.BodyY;
                    const float BNY = SR.BodySinW * SR.BodyX + SR.BodyCosW * SR.BodyY;
                    SR.BodyX = BNX;
                    SR.BodyY = BNY;
                    DropSumR += SR.OscX + SR.BodyX + WR * SR.ClickEnv;
                    SR.ClickEnv *= ClickDecay;
                    if (FMath::Abs(SR.OscX) + FMath::Abs(SR.OscY) + FMath::Abs(SR.BodyX) + FMath::Abs(SR.BodyY) + SR.ClickEnv < 1e-5f)
                    {
                        SR.bActive = false;
                    }
                }
            }
            if (DropOutScale > 1e-4f)
            {
                OutL += (DropSumL * 0.88f + DropSumR * 0.24f) * DropOutScale;
                OutR += (DropSumR * 0.88f + DropSumL * 0.24f) * DropOutScale;
            }
        }

        AmbBus.BufL[I] += OutL * TvG;
        AmbBus.BufR[I] += OutR * TvG;
    }

    // Item 458 M8: Zero-allocation subtle procedural distant thunder roll (35-110 Hz deep atmospheric
    // sub-rumble + 120-340 Hz multi-echo cloud roll, softly attenuated under bridges/cabin, never harsh).
    if (D.Thunder.bActive)
    {
        auto& Th = D.Thunder;
        const float SubLpCoef = 1.f - FMath::Exp(-2.f * UE_PI * 82.f * Dt);
        const float MidLpCoef = 1.f - FMath::Exp(-2.f * UE_PI * 260.f * Dt);
        const float ModCoef = 1.f - FMath::Exp(-2.f * UE_PI * 2.8f * Dt);
        // Tasteful, distant acoustic presence: attenuated gently in cabin & under bridges, zero fatigue at high speed
        const float ShelterAtten = FMath::Lerp(1.0f, 0.58f, D.ListenerOcclSmooth) * FMath::Lerp(1.0f, 0.78f, CabinWeight);
        const float MasterThunderGain = Th.Intensity * 0.24f * ShelterAtten * SpeedDuck;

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

            // Soft distant swell (0..0.18 s rise) -> rolling multi-echo valley -> long atmospheric tail
            const float Attack = FMath::SmoothStep(0.0f, 0.09f, U);
            const float Decay = FMath::Pow(1.0f - U, 1.75f);
            // Filtered random rolling modulation (zero periodic sine LFOs)
            Th.RumbleMod1 += ModCoef * (D.Rng.NextUnit() - Th.RumbleMod1);
            Th.RumbleMod2 += ModCoef * (Th.RumbleMod1 - Th.RumbleMod2);
            const float RollWave = 0.45f + 1.15f * FMath::Clamp(Th.RumbleMod2, 0.f, 1.f);
            const float Env = Attack * Decay * RollWave * MasterThunderGain;

            const float NL = D.Rng.NextSigned();
            const float NR = D.Rng.NextSigned();
            Th.SubLp1L += SubLpCoef * (NL - Th.SubLp1L);
            Th.SubLp2L += SubLpCoef * (Th.SubLp1L - Th.SubLp2L);
            Th.SubLp1R += SubLpCoef * (NR - Th.SubLp1R);
            Th.SubLp2R += SubLpCoef * (Th.SubLp1R - Th.SubLp2R);

            Th.MidLpL += MidLpCoef * (NL - Th.MidLpL);
            Th.MidLpR += MidLpCoef * (NR - Th.MidLpR);

            // Distant air absorption kills >350 Hz; keep rich sub-bass rumble + warm low-mid distant roll
            const float SigL = (Th.SubLp2L * 3.8f + (Th.MidLpL - Th.SubLp2L) * 0.75f) * Env;
            const float SigR = (Th.SubLp2R * 3.8f + (Th.MidLpR - Th.SubLp2R) * 0.75f) * Env;

            AmbBus.BufL[I] += SigL * (0.45f + 0.55f * Th.GainL) * ThTvG;
            AmbBus.BufR[I] += SigR * (0.45f + 0.55f * Th.GainR) * ThTvG;
        }
    }
}
}
