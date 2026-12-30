#include "TourSound.h"
#include "TourAudioTireProfile.h"
#include "TourAudioChassisProfile.h"

namespace TourSound
{
using namespace TourAudio;

void FVoice::RenderAeroWindSubBlock(int32 Count)
{
    namespace TA = TourAudio::TireAcoustics;
    namespace AA = TourAudio::AeroAcoustics;
    namespace DA = TourAudio::DynamicAeroAcoustics;
    namespace DAA = TourAudio::DamageAeroAcoustics;
    namespace GE = TourAudio::GroundEffectAcoustics;
    namespace WF = TourAudio::WindFieldAcoustics;

    FAudioBusStrip& WindBus = Mixer.Bus(EAudioBus::AeroWind);
    if (State.Wind <= 0.001f) return;

    if (!AeroDsp.bFiltersInit)
    {
        AeroDsp.DirtyVortexBpL.Tune(Rate, DA::DirtyVortexHzL, DA::DirtyVortexQ);
        AeroDsp.DirtyVortexBpR.Tune(Rate, DA::DirtyVortexHzR, DA::DirtyVortexQ);
        AeroDsp.YawShearBpL.Tune(Rate, DA::YawShearBaseHz, DA::YawShearQ);
        AeroDsp.YawShearBpR.Tune(Rate, DA::YawShearBaseHz * 1.04f, DA::YawShearQ);
        AeroDsp.CabinBoomBpL.Tune(Rate, DA::CabinBoomHzL, DA::CabinBoomQ);
        AeroDsp.CabinBoomBpR.Tune(Rate, DA::CabinBoomHzR, DA::CabinBoomQ);
        AeroDsp.AeroDmgWhistleBpL.Tune(Rate, DAA::AeroWhistleHzLo, DAA::AeroWhistleQ);
        AeroDsp.AeroDmgWhistleBpR.Tune(Rate, DAA::AeroWhistleHzLo * 1.07f, DAA::AeroWhistleQ);
        AeroDsp.CarbonFlutterBpL.Tune(Rate, DAA::CarbonFlutterHzL, DAA::CarbonFlutterQ);
        AeroDsp.CarbonFlutterBpR.Tune(Rate, DAA::CarbonFlutterHzR, DAA::CarbonFlutterQ);
        AeroDsp.GroundSealLowBpL.Tune(Rate, GE::SealLowHzL, GE::SealLowQ);
        AeroDsp.GroundSealLowBpR.Tune(Rate, GE::SealLowHzR, GE::SealLowQ);
        AeroDsp.GroundSealMidBpL.Tune(Rate, GE::SealMidHzL, GE::SealMidQ);
        AeroDsp.GroundSealMidBpR.Tune(Rate, GE::SealMidHzR, GE::SealMidQ);
        AeroDsp.StandstillWingBpL.Tune(Rate, WF::StandstillWingHz, WF::StandstillWindQ);
        AeroDsp.StandstillWingBpR.Tune(Rate, WF::StandstillWingHz * 1.06f, WF::StandstillWindQ);
        AeroDsp.StandstillSeamBpL.Tune(Rate, WF::StandstillSeamHz, WF::StandstillWindQ);
        AeroDsp.StandstillSeamBpR.Tune(Rate, WF::StandstillSeamHz * 1.05f, WF::StandstillWindQ);
        AeroDsp.bFiltersInit = true;
    }

    const float GroundSpeedKph = FMath::Clamp(State.SpeedKph, 0.f, TA::MaxClampedSpeedKph);
    const float GroundSpeedMps = GroundSpeedKph * TA::KphToMps;
    const bool bHasRelativeAir = (FMath::IsFinite(State.RelativeAirSpeedMps) && State.RelativeAirSpeedMps >= 0.f);
    const float AirSpeedMps = bHasRelativeAir
        ? FMath::Clamp(State.RelativeAirSpeedMps, 0.f, TA::MaxClampedSpeedKph * TA::KphToMps)
        : GroundSpeedMps;
    const float AirSpeedKph = AirSpeedMps * 3.6f;
    const float V = FMath::Clamp(AirSpeedKph / TA::RefMaxSpeedKph, 0.f, 1.25f);
    const float DensityRatio = FMath::IsFinite(State.AirDensityRatio)
        ? FMath::Clamp(State.AirDensityRatio, WF::DensityRatioMin, WF::DensityRatioMax)
        : 1.0f;
    const float SubDt = Dt * float(Count);
    // Audio 4.0 Wave 4.0A: 6-camera physical aero wind weights (Roof = max open-air exposure, zero cabin boom;
    // Bumper = strong ground-effect floor seal & clean airflow; Onboard = max cabin boom & windshield LPF).
    const float HoodAmt = Unit(Persp.Enclosure);
    const float CabinBoomAmt = Unit(Persp.CabinWindBoom);
    const float OpenWindExp = FMath::Clamp(Persp.OpenWindExposure, 0.f, 1.25f);
    const float RoadProx = Unit(Persp.RoadProximity);
    const float GustAlpha = Unit(FMath::IsFinite(State.WindGustAlpha) ? State.WindGustAlpha : 0.f);
    const float CrosswindMps = FMath::IsFinite(State.AmbientCrosswindMps) ? FMath::Clamp(State.AmbientCrosswindMps, -40.f, 40.f) : 0.f;

    // Standstill Grid Natural Track Air Floor + Strong Ambient Wind Across Wing & Cabin Seams
    const float GridFade = 1.f - FMath::SmoothStep(DA::GridAirFadeStartKph, DA::GridAirFadeEndKph, GroundSpeedKph);
    const float AmbientWindMagMps = FMath::Max(FMath::Abs(CrosswindMps), bHasRelativeAir ? FMath::Max(AirSpeedMps - GroundSpeedMps, 0.f) : 0.f);
    const float StandstillWindTarget = (GridFade > 0.001f && AmbientWindMagMps >= WF::StandstillWindOnsetMps)
        ? (GridFade * FMath::SmoothStep(WF::StandstillWindOnsetMps, WF::StandstillWindFullMps, AmbientWindMagMps) * (1.f + 0.45f * GustAlpha))
        : 0.f;
    AeroDsp.StandstillWindEnv += ComputeRateEnvCoef(SubDt, 14.f) * (StandstillWindTarget - AeroDsp.StandstillWindEnv);
    if (AeroDsp.StandstillWindEnv < 1e-4f && StandstillWindTarget <= 0.f) AeroDsp.StandstillWindEnv = 0.f;

    if (GridFade > 0.001f || AeroDsp.StandstillWindEnv > 1e-4f)
    {
        const float GridLpCoef = ComputeOnePoleLpCoef(Rate, DA::GridAirLpHz);
        const float GridGain = DA::GridAirGain * GridFade * FMath::Lerp(1.f, 0.65f, HoodAmt);
        const float WindHowlGain = AeroDsp.StandstillWindEnv * WF::StandstillWindGain * DensityRatio;
        const bool bRunHowl = (WindHowlGain > TA::ActiveSampleEpsilon);
        for (int32 I = 0; I < Count; ++I)
        {
            const float NL = Rng.NextSigned();
            const float NR = Rng.NextSigned();
            AeroDsp.GridAirLpL += GridLpCoef * (NL - AeroDsp.GridAirLpL);
            AeroDsp.GridAirLpR += GridLpCoef * (NR - AeroDsp.GridAirLpR);
            float OutL = AeroDsp.GridAirLpL * GridGain;
            float OutR = AeroDsp.GridAirLpR * GridGain;
            if (bRunHowl)
            {
                OutL += (AeroDsp.StandstillWingBpL.Tick(NL) * 0.72f + AeroDsp.StandstillSeamBpL.Tick(NL) * 0.42f * FMath::Lerp(0.55f, 1.15f, HoodAmt)) * WindHowlGain;
                OutR += (AeroDsp.StandstillWingBpR.Tick(NR) * 0.72f + AeroDsp.StandstillSeamBpR.Tick(NR) * 0.42f * FMath::Lerp(0.55f, 1.15f, HoodAmt)) * WindHowlGain;
            }
            WindBus.BufL[I] += OutL;
            WindBus.BufR[I] += OutR;
        }
    }

    if (V < AA::MinSpeedNorm) return;

    const bool bGT3 = IsGt3IceProfile(State.Profile);
    const float RateScale = TA::NominalSampleRateHz / Rate;

    // Smooth slipstream AeroDraft & combined chassis + ambient crosswind yaw angle
    const float DraftCoef = ComputeRateEnvCoef(SubDt, DA::DraftSmoothRateHz);
    const float TargetDraft = Unit(FMath::IsFinite(State.AeroDraft) ? State.AeroDraft : 0.f);
    AeroDsp.PrevDraftSmooth = AeroDsp.DraftSmooth;
    AeroDsp.DraftSmooth += DraftCoef * (TargetDraft - AeroDsp.DraftSmooth);
    if (AeroDsp.DraftSmooth < 1e-4f && TargetDraft <= 0.f) AeroDsp.DraftSmooth = 0.f;

    const float DraftDropRate = (AeroDsp.PrevDraftSmooth - AeroDsp.DraftSmooth) / FMath::Max(SubDt, 1e-4f);
    if (DraftDropRate > DA::PullOutRateThreshold && V > 0.35f)
    {
        const float PullAmt = FMath::Clamp(DraftDropRate * 0.45f * V, 0.15f, 1.f);
        AeroDsp.PullOutEnv = FMath::Max(AeroDsp.PullOutEnv, PullAmt);
    }
    AeroDsp.PullOutEnv *= FMath::Exp(-SubDt / DA::PullOutDecaySec);
    if (AeroDsp.PullOutEnv < 1e-4f) AeroDsp.PullOutEnv = 0.f;

    const float CrosswindYawRad = (FMath::Abs(CrosswindMps) > 0.25f)
        ? FMath::Atan2(CrosswindMps, FMath::Max(AirSpeedMps, WF::CrosswindMinSpeedMps))
        : 0.f;
    const float TargetYaw = FMath::Clamp(
        (FMath::IsFinite(State.AeroYawRad) ? State.AeroYawRad : 0.f) + CrosswindYawRad,
        -1.2f, 1.2f);
    AeroDsp.YawSmooth += DraftCoef * (TargetYaw - AeroDsp.YawSmooth);
    if (FMath::Abs(AeroDsp.YawSmooth) < 1e-4f && FMath::Abs(TargetYaw) < 1e-4f) AeroDsp.YawSmooth = 0.f;

    // Layer A: Laminar wind pressure scaled by real relative airspeed, dynamic pressure density ratio (rho / 1.225),
    // real all-weather WindGustAlpha (gated so legacy dry frames with RelativeAirSpeedMps < 0 stay bit-identical),
    // slipstream reduction & pull-out rebound.
    const float Draft = AeroDsp.DraftSmooth;
    const float LaminarDrop = 1.f - DA::DraftLaminarReduction * Draft;
    const float PullOutBoost = 1.f + DA::PullOutReboundGain * AeroDsp.PullOutEnv;
    const bool bApplyAllWeatherGust = bHasRelativeAir || (FMath::Abs(CrosswindMps) > 0.01f) || (State.RainIntensity > 0.001f);
    const float GustGainMul = bApplyAllWeatherGust ? (1.f + WF::GustCouplingDepth * GustAlpha) : 1.f;
    const double WindStep = double(FMath::Clamp(0.72f + 0.65f * V, 0.70f, 1.50f)) * double(RateScale);
    const float BaseGain = AA::WindBaseGain * V * (0.55f + 0.85f * V) * DensityRatio * GustGainMul
        * (1.f + AA::WindHoodBoost * CabinBoomAmt + 0.14f * FMath::Max(OpenWindExp - 1.f, 0.f)) * LaminarDrop * PullOutBoost;

    const float GustLpCoef = ComputeOnePoleLpCoef(Rate, AA::WindGustLpHz);
    const float AirSheenGain = FMath::SmoothStep(AA::AirSheenMinKph, AA::AirSheenFullKph, AirSpeedKph)
        * (bGT3 ? AA::AirSheenGainGt3 : AA::AirSheenGainEv) * DensityRatio * GustGainMul
        * FMath::Lerp(0.72f, 1.f + DA::ChaseOpenSheenGain, FMath::Clamp(OpenWindExp, 0.f, 1.15f)) * LaminarDrop * PullOutBoost;
    const float AirHpCoef = ComputeOnePoleLpCoef(Rate, AA::AirSheenHpHz);

    // Layer B: Slipstream dirty-air buffeting (strictly 0 cycles when AeroDraft < 0.01)
    const bool bRunDirtyAir = (Draft > DA::DraftBypassEpsilon);
    const float DynPress = FMath::Clamp(V * V * DensityRatio, 0.f, 1.6f);
    const float BuffetLpCoef = bRunDirtyAir ? ComputeOnePoleLpCoef(Rate, DA::BuffetLpHz) : 0.f;
    const float VortexLpCoef = bRunDirtyAir ? ComputeOnePoleLpCoef(Rate, 460.f) : 0.f;
    const float BuffetGain = bRunDirtyAir ? (Draft * DynPress * DA::BuffetGain * FMath::Lerp(0.85f, 1.15f, HoodAmt)) : 0.f;
    const float VortexGain = bRunDirtyAir ? (Draft * DynPress * DA::DirtyVortexGain * 1.45f) : 0.f;

    // Layer C: Crosswind yaw shear (A-pillar / mirror 600-2400 Hz asymmetric windward bias)
    const float AbsYaw = FMath::Abs(AeroDsp.YawSmooth);
    const bool bRunYawShear = (AbsYaw > DA::YawBypassRad && V > 0.15f);
    float YawGainL = 0.f, YawGainR = 0.f;
    if (bRunYawShear)
    {
        const float YawNorm = FMath::SmoothStep(DA::YawBypassRad, DA::YawFullRad, AbsYaw);
        const float YawHz = FMath::Clamp(DA::YawShearBaseHz + DA::YawShearSpanHz * FMath::Clamp(0.55f * V + 0.45f * YawNorm, 0.f, 1.f), 600.f, 2400.f);
        if (FMath::Abs(YawHz - AeroDsp.LastYawShearHz) > 20.f || AeroDsp.LastYawShearHz <= 0.f)
        {
            AeroDsp.YawShearBpL.Tune(Rate, YawHz, DA::YawShearQ);
            AeroDsp.YawShearBpR.Tune(Rate, FMath::Min(YawHz * 1.045f, 2450.f), DA::YawShearQ);
            AeroDsp.LastYawShearHz = YawHz;
        }
        const float YawSign = (AeroDsp.YawSmooth >= 0.f) ? 1.f : -1.f;
        const float YawTotal = YawNorm * FMath::Clamp(V * 1.1f, 0.f, 1.3f) * DensityRatio * (1.f + 0.35f * GustAlpha) * DA::YawShearGain;
        YawGainL = YawTotal * (1.f - DA::YawWindwardPanBias * YawSign);
        YawGainR = YawTotal * (1.f + DA::YawWindwardPanBias * YawSign);
    }

    // Layer E (Audio 2.0 Wave 2.0-A): Physics 1.6 Front/Rear Aero Damage Vortex Whistle & Loose Carbon Panel Flutter
    // Strictly 0-cost bypassed when DamageFrontAero <= 0.12 && DamageRearAero <= 0.12 (or Speed < 70 km/h)!
    const float FrontDmg = Unit(FMath::IsFinite(State.DamageFrontAero) ? State.DamageFrontAero : 0.f);
    const float RearDmg  = Unit(FMath::IsFinite(State.DamageRearAero)  ? State.DamageRearAero  : 0.f);
    const float MaxAeroDmg = FMath::Max(FrontDmg, RearDmg);
    const float TargetAeroDmg = (MaxAeroDmg > DAA::AeroDamageOnset && AirSpeedKph > DAA::AeroDamageMinSpeedKph)
        ? (FMath::SmoothStep(DAA::AeroDamageOnset, 1.f, MaxAeroDmg)
            * FMath::SmoothStep(DAA::AeroDamageMinSpeedKph, DAA::AeroDamageFullSpeedKph, AirSpeedKph) * DensityRatio)
        : 0.f;
    AeroDsp.AeroDmgSmooth += ComputeRateEnvCoef(SubDt, DAA::DamageSmoothRateHz) * (TargetAeroDmg - AeroDsp.AeroDmgSmooth);
    if (AeroDsp.AeroDmgSmooth < 1e-4f && TargetAeroDmg <= 0.f) AeroDsp.AeroDmgSmooth = 0.f;
    const bool bRunAeroDamage = (AeroDsp.AeroDmgSmooth > TA::ActiveGainEpsilon);
    float DmgWhistleGain = 0.f, DmgFlutterGain = 0.f, FlutterModCoef = 0.f;
    if (bRunAeroDamage)
    {
        const float WhistleHz = FMath::Clamp(FMath::Lerp(DAA::AeroWhistleHzLo, DAA::AeroWhistleHzHi, FMath::Clamp(V, 0.f, 1.f)),
            DAA::AeroWhistleHzLo, DAA::AeroWhistleHzHi);
        if (FMath::Abs(WhistleHz - AeroDsp.LastAeroDmgWhistleHz) > 25.f || AeroDsp.LastAeroDmgWhistleHz <= 0.f)
        {
            AeroDsp.AeroDmgWhistleBpL.Tune(Rate, WhistleHz, DAA::AeroWhistleQ);
            AeroDsp.AeroDmgWhistleBpR.Tune(Rate, WhistleHz * 1.09f, DAA::AeroWhistleQ);
            AeroDsp.LastAeroDmgWhistleHz = WhistleHz;
        }
        const float DmgSpeedScale = FMath::Clamp(DynPress, 0.12f, 1.45f);
        DmgWhistleGain = AeroDsp.AeroDmgSmooth * DmgSpeedScale * DAA::AeroWhistleGain;
        DmgFlutterGain = AeroDsp.AeroDmgSmooth * DmgSpeedScale * DAA::CarbonFlutterGain * (0.75f + 0.55f * FrontDmg);
        FlutterModCoef = ComputeOnePoleLpCoef(Rate, DAA::CarbonFlutterModHz + 12.f * V);
    }

    // Layer F (Audio 2.0 Wave 2.0-A): Activated Deadline #2 — AeroRideHeightFrontM Ground-Effect Floor Seal Surge (14-45 mm)
    // Strictly 0-cost bypassed when GroundSpeedKph <= 120 or AeroRideHeightFrontM >= 0.045 m (default 0.10 m)!
    const float RideHeightM = FMath::IsFinite(State.AeroRideHeightFrontM) ? FMath::Clamp(State.AeroRideHeightFrontM, 0.f, 0.40f) : 0.10f;
    const float TargetSeal = (bGT3 && GroundSpeedKph > GE::MinSpeedKph && RideHeightM < GE::RideHeightOnsetM)
        ? ((1.f - FMath::SmoothStep(GE::RideHeightPeakM, GE::RideHeightOnsetM, RideHeightM))
            * FMath::SmoothStep(GE::MinSpeedKph, GE::FullSpeedKph, GroundSpeedKph) * DensityRatio)
        : 0.f;
    AeroDsp.GroundSealEnv += ComputeRateEnvCoef(SubDt, GE::SealSmoothRateHz) * (TargetSeal - AeroDsp.GroundSealEnv);
    if (AeroDsp.GroundSealEnv < 1e-4f && TargetSeal <= 0.f) AeroDsp.GroundSealEnv = 0.f;
    const bool bRunGroundSeal = (AeroDsp.GroundSealEnv > TA::ActiveGainEpsilon);
    const float GroundSealGain = bRunGroundSeal
        ? (AeroDsp.GroundSealEnv * GE::SealGain * FMath::Lerp(1.f, GE::SealHoodBoost, FMath::Max(HoodAmt, RoadProx))) : 0.f;

    // Layer D: Perspective physical split
    const bool bRunHoodWind = (CabinBoomAmt > 0.01f);
    const float CabinLpCoef = bRunHoodWind ? ComputeOnePoleLpCoef(Rate, DA::CabinWindLpHz) : 0.f;
    const float CabinBoomGain = bRunHoodWind ? (CabinBoomAmt * DA::CabinBoomGain * BaseGain) : 0.f;
    const float CabinLpMix = CabinBoomAmt * DA::CabinWindLpBlend;
    const float ChaseOpenCoef = (OpenWindExp > 0.01f) ? ComputeOnePoleLpCoef(Rate, DA::ChaseOpenHpHz) : 0.f;
    const float ChaseOpenMix = OpenWindExp * DA::ChaseOpenSheenGain;

    for (int32 I = 0; I < Count; ++I)
    {
        float WL = 0.f, WR = 0.f;
        SampleLoopLinearStereo(Bank->TrackAeroWind, WindPos, WindStep, WL, WR);

        const float GustNz = Rng.NextSigned();
        GustLp1 += GustLpCoef * (GustNz - GustLp1);
        GustLp2 += GustLpCoef * (GustLp1 - GustLp2);
        const float Gust = 1.f + FMath::Clamp(GustLp2 * 4.5f, -AA::WindGustDepth, AA::WindGustDepth);
        const float G = BaseGain * Gust;

        float OutL = WL * G;
        float OutR = WR * G;

        if (bRunHoodWind)
        {
            const float BoomL = AeroDsp.CabinBoomBpL.Tick(WL) * CabinBoomGain;
            const float BoomR = AeroDsp.CabinBoomBpR.Tick(WR) * CabinBoomGain;
            AeroDsp.CabinWindLpL += CabinLpCoef * (OutL - AeroDsp.CabinWindLpL);
            AeroDsp.CabinWindLpR += CabinLpCoef * (OutR - AeroDsp.CabinWindLpR);
            OutL = FMath::Lerp(OutL, AeroDsp.CabinWindLpL, CabinLpMix) + BoomL;
            OutR = FMath::Lerp(OutR, AeroDsp.CabinWindLpR, CabinLpMix) + BoomR;
        }
        if (ChaseOpenMix > 0.002f)
        {
            AeroDsp.ChaseOpenHpLpL += ChaseOpenCoef * (OutL - AeroDsp.ChaseOpenHpLpL);
            AeroDsp.ChaseOpenHpLpR += ChaseOpenCoef * (OutR - AeroDsp.ChaseOpenHpLpR);
            OutL += (OutL - AeroDsp.ChaseOpenHpLpL) * ChaseOpenMix;
            OutR += (OutR - AeroDsp.ChaseOpenHpLpR) * ChaseOpenMix;
        }

        if (AirSheenGain > TA::ActiveSampleEpsilon)
        {
            const float NL = Rng.NextSigned();
            const float NR = Rng.NextSigned();
            WindAirLpL += AirHpCoef * (NL - WindAirLpL);
            WindAirLpR += AirHpCoef * (NR - WindAirLpR);
            OutL += (NL - WindAirLpL) * AirSheenGain;
            OutR += (NR - WindAirLpR) * AirSheenGain;
        }

        if (bRunDirtyAir)
        {
            const float NL = Rng.NextSigned();
            const float NR = Rng.NextSigned();
            AeroDsp.BuffetLp1L += BuffetLpCoef * (NL - AeroDsp.BuffetLp1L);
            AeroDsp.BuffetLp2L += BuffetLpCoef * (AeroDsp.BuffetLp1L - AeroDsp.BuffetLp2L);
            AeroDsp.BuffetLp1R += BuffetLpCoef * (NR - AeroDsp.BuffetLp1R);
            AeroDsp.BuffetLp2R += BuffetLpCoef * (AeroDsp.BuffetLp1R - AeroDsp.BuffetLp2R);
            const float BufL = 0.68f * FastTanh(AeroDsp.BuffetLp2L * 5.2f * BuffetGain);
            const float BufR = 0.68f * FastTanh(AeroDsp.BuffetLp2R * 5.2f * BuffetGain);
            AeroDsp.VortexLp1L += VortexLpCoef * (AeroDsp.DirtyVortexBpL.Tick(NL) - AeroDsp.VortexLp1L);
            AeroDsp.VortexLp2L += VortexLpCoef * (AeroDsp.VortexLp1L - AeroDsp.VortexLp2L);
            AeroDsp.VortexLp1R += VortexLpCoef * (AeroDsp.DirtyVortexBpR.Tick(NR) - AeroDsp.VortexLp1R);
            AeroDsp.VortexLp2R += VortexLpCoef * (AeroDsp.VortexLp1R - AeroDsp.VortexLp2R);
            OutL += BufL + AeroDsp.VortexLp2L * VortexGain;
            OutR += BufR + AeroDsp.VortexLp2R * VortexGain;
        }

        if (bRunYawShear)
        {
            const float NL = Rng.NextSigned();
            const float NR = Rng.NextSigned();
            OutL += AeroDsp.YawShearBpL.Tick(NL) * YawGainL;
            OutR += AeroDsp.YawShearBpR.Tick(NR) * YawGainR;
        }

        if (bRunAeroDamage)
        {
            const float NL = Rng.NextSigned();
            const float NR = Rng.NextSigned();
            AeroDsp.CarbonFlutterModLpL += FlutterModCoef * (NL - AeroDsp.CarbonFlutterModLpL);
            AeroDsp.CarbonFlutterModLpR += FlutterModCoef * (NR - AeroDsp.CarbonFlutterModLpR);
            const float FlutModL = 0.60f + 0.55f * FMath::Clamp(AeroDsp.CarbonFlutterModLpL * 4.2f, -0.8f, 1.f);
            const float FlutModR = 0.60f + 0.55f * FMath::Clamp(AeroDsp.CarbonFlutterModLpR * 4.2f, -0.8f, 1.f);
            OutL += AeroDsp.AeroDmgWhistleBpL.Tick(NL) * DmgWhistleGain + AeroDsp.CarbonFlutterBpL.Tick(NL * 1.4f) * DmgFlutterGain * FlutModL;
            OutR += AeroDsp.AeroDmgWhistleBpR.Tick(NR) * DmgWhistleGain + AeroDsp.CarbonFlutterBpR.Tick(NR * 1.4f) * DmgFlutterGain * FlutModR;
        }

        if (bRunGroundSeal)
        {
            const float NL = Rng.NextSigned();
            const float NR = Rng.NextSigned();
            const float SealL = AeroDsp.GroundSealLowBpL.Tick(NL * 1.4f + WL * 0.5f) * 0.85f + AeroDsp.GroundSealMidBpL.Tick(NL) * 0.52f;
            const float SealR = AeroDsp.GroundSealLowBpR.Tick(NR * 1.4f + WR * 0.5f) * 0.85f + AeroDsp.GroundSealMidBpR.Tick(NR) * 0.52f;
            OutL += FastTanh(SealL * 1.25f) * GroundSealGain;
            OutR += FastTanh(SealR * 1.25f) * GroundSealGain;
        }

        WindBus.BufL[I] += OutL;
        WindBus.BufR[I] += OutR;
    }
}
}
