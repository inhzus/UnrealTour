#include "TourSound.h"
#include "TourAudioTireProfile.h"
#include "TourAudioChassisProfile.h"

namespace TourSound
{
using namespace TourAudio;

void FVoice::RenderBrakesSubBlock(int32 Count, const FBrakeSubBlockTargets& T)
{
    namespace TA = TourAudio::TireAcoustics;
    namespace TS = TourAudio::TireSynthTuning;
    namespace BA = TourAudio::BrakeAcoustics;

    FTiresBrakesDsp& D = TiresBrakes;
    FAudioBusStrip& BrakeBus = Mixer.Bus(EAudioBus::BrakesAndAssists);
    const FBrakeMaterialAcousticProfile BrkMat = GetBrakeMaterialProfile(T.BrakeDiscMaterial, State.Profile);

    // Audio 2.1 Pillar D: Wet Brake Disc Water-Film Clearing Wipe (0 CPU on dry tracks).
    // When off-brake on a wet track, water film accumulates on the rotors; initial brake application
    // wipes the film off over ~220 ms (briefly damping metallic squeal and adding subtle 1.8-4.8 kHz clearing hiss).
    const float WipeBite[2] = { D.BrakeBiteGainL, D.BrakeBiteGainR };
    for (int32 S = 0; S < 2; ++S)
    {
        if (T.SideWetness[S] > 0.05f || D.WetDiscFilm[S] > 0.005f)
        {
            const bool bBrakingNow = (WipeBite[S] > 0.06f && T.SpeedKph > BA::MinSpeedKph);
            if (bBrakingNow)
            {
                const float WipeCoef = ComputeTauEnvCoef(T.SubDt, 0.22f);
                D.WetDiscFilm[S] += WipeCoef * (0.f - D.WetDiscFilm[S]);
            }
            else if (T.SideWetness[S] > 0.05f && T.SpeedKph > BA::MinSpeedKph)
            {
                const float RechargeCoef = ComputeTauEnvCoef(T.SubDt, 0.80f);
                D.WetDiscFilm[S] += RechargeCoef * (T.SideWetness[S] - D.WetDiscFilm[S]);
            }
            else
            {
                D.WetDiscFilm[S] *= FMath::Exp(-T.SubDt / 1.2f);
            }
            if (D.WetDiscFilm[S] < 0.003f && T.SideWetness[S] <= 0.05f) D.WetDiscFilm[S] = 0.f;
        }
    }
    const bool bRunWetWipe = ((D.WetDiscFilm[0] > 0.01f && D.BrakeBiteGainL > 0.04f)
                           || (D.WetDiscFilm[1] > 0.01f && D.BrakeBiteGainR > 0.04f));
    if (bRunWetWipe)
    {
        const float WipeHpCoef = ComputeOnePoleLpCoef(Rate, 1800.f);
        const float WipeLpCoef = ComputeOnePoleLpCoef(Rate, 4800.f);
        const float WipeGainL = D.WetDiscFilm[0] * FMath::Min(D.BrakeBiteGainL, 1.0f) * 0.22f * FMath::Lerp(1.f, 0.72f, T.HoodPersp);
        const float WipeGainR = D.WetDiscFilm[1] * FMath::Min(D.BrakeBiteGainR, 1.0f) * 0.22f * FMath::Lerp(1.f, 0.72f, T.HoodPersp);
        for (int32 I = 0; I < Count; ++I)
        {
            float WL = 0.f, WR = 0.f;
            if (WipeGainL > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.WetFilmHpLp[0] += WipeHpCoef * (Nz - D.WetFilmHpLp[0]);
                D.WetFilmLp[0] += WipeLpCoef * ((Nz - D.WetFilmHpLp[0]) - D.WetFilmLp[0]);
                WL = D.WetFilmLp[0] * WipeGainL;
            }
            if (WipeGainR > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.WetFilmHpLp[1] += WipeHpCoef * (Nz - D.WetFilmHpLp[1]);
                D.WetFilmLp[1] += WipeLpCoef * ((Nz - D.WetFilmHpLp[1]) - D.WetFilmLp[1]);
                WR = D.WetFilmLp[1] * WipeGainR;
            }
            BrakeBus.BufL[I] += WL * TA::SidePanMain + WR * TA::SidePanCross;
            BrakeBus.BufR[I] += WR * TA::SidePanMain + WL * TA::SidePanCross;
        }
    }

    // Layer 1 & 3: Cast-Iron GT3 / Carbon-Ceramic SU7 Pad Bite, Low-Speed Stick-Slip Groan & Slotted-Disc Whir
    const bool bRunBite = (D.BrakeBiteGainL > TA::ActiveGainEpsilon || D.BrakeBiteGainR > TA::ActiveGainEpsilon);
    const bool bRunWhir = (D.BrakeWhirGainL > TA::ActiveGainEpsilon || D.BrakeWhirGainR > TA::ActiveGainEpsilon);
    const bool bRunLowGroan = (D.BrakeLowGroanEnvL > TA::ActiveGainEpsilon || D.BrakeLowGroanEnvR > TA::ActiveGainEpsilon);
    if (bRunBite || bRunWhir || bRunLowGroan)
    {
        const double BrkStep = double(FMath::Clamp(TS::BrakeStepBase + TS::BrakeStepSlope * T.SpeedNorm, TS::BrakeStepMin, TS::BrakeStepMax)) * double(T.RateScale);
        const float BiteGL = D.BrakeBiteGainL * BA::BiteScale;
        const float BiteGR = D.BrakeBiteGainR * BA::BiteScale;
        const float GroanScale = T.bGT3 ? BA::GroanScaleGt3 : (BA::GroanScaleEv * 0.60f);
        const float CeramicSubTrim = T.bGT3 ? 0.f : TS::CeramicSubTrimEv;
        const float GroanGL = D.BrakeGroanGainL * GroanScale;
        const float GroanGR = D.BrakeGroanGainR * GroanScale;
        const float GroanLpCoef = ComputeOnePoleLpCoef(Rate, BA::GroanLpHz);

        const float LowGroanGL = D.BrakeLowGroanEnvL * BrkMat.LowGroanGain * FMath::Lerp(1.f, 1.28f, T.HoodPersp);
        const float LowGroanGR = D.BrakeLowGroanEnvR * BrkMat.LowGroanGain * FMath::Lerp(1.f, 1.28f, T.HoodPersp);
        const float GroanStickCoef = ComputeOnePoleLpCoef(Rate, BrkMat.LowGroanStickHz);
        if (bRunLowGroan)
        {
            const float SpeedPitch = 0.86f + 0.28f * FMath::Clamp(T.SpeedKph / 45.f, 0.f, 1.f);
            const float GHzL0 = BrkMat.LowGroanHz0L * SpeedPitch;
            const float GHzR0 = BrkMat.LowGroanHz0R * SpeedPitch;
            if (FMath::Abs(GHzL0 - D.LastLowGroanHzL) > 3.5f || D.LastLowGroanHzL <= 0.f)
            {
                D.BrakeLowGroanBp0L.Tune(Rate, GHzL0, BrkMat.LowGroanQ);
                D.BrakeLowGroanBp1L.Tune(Rate, BrkMat.LowGroanHz1L * SpeedPitch, BrkMat.LowGroanQ * 1.08f);
                D.LastLowGroanHzL = GHzL0;
            }
            if (FMath::Abs(GHzR0 - D.LastLowGroanHzR) > 3.5f || D.LastLowGroanHzR <= 0.f)
            {
                D.BrakeLowGroanBp0R.Tune(Rate, GHzR0, BrkMat.LowGroanQ);
                D.BrakeLowGroanBp1R.Tune(Rate, BrkMat.LowGroanHz1R * SpeedPitch, BrkMat.LowGroanQ * 1.08f);
                D.LastLowGroanHzR = GHzR0;
            }
        }

        const float FallbackRevHz = T.SpeedMps / (2.f * UE_PI * BA::DefaultDiscRadiusM);
        const float WheelRevHzL = (T.WhirWheelRevHzDen[0] > 1e-4f) ? (T.WhirWheelRevHzNum[0] / T.WhirWheelRevHzDen[0]) : FallbackRevHz;
        const float WheelRevHzR = (T.WhirWheelRevHzDen[1] > 1e-4f) ? (T.WhirWheelRevHzNum[1] / T.WhirWheelRevHzDen[1]) : FallbackRevHz;
        const float SlotHzL = FMath::Clamp(BA::SlottedDiscSlotsPerRev * WheelRevHzL, TS::WhirMinHz, TS::WhirMaxHz);
        const float SlotHzR = FMath::Clamp(BA::SlottedDiscSlotsPerRev * WheelRevHzR * TS::WhirRightDetune, TS::WhirMinHz, TS::WhirMaxHz);
        const float WhirQ = T.bGT3 ? BA::WhirQGt3 : BA::WhirQEv;
        if (D.BrakeWhirGainL > TA::ActiveSampleEpsilon && FMath::Abs(SlotHzL - D.LastWhirHzL) > 3.5f)
        {
            D.DiscWhirBpL.Tune(Rate, SlotHzL, WhirQ);
            D.LastWhirHzL = SlotHzL;
        }
        if (D.BrakeWhirGainR > TA::ActiveSampleEpsilon && FMath::Abs(SlotHzR - D.LastWhirHzR) > 3.5f)
        {
            D.DiscWhirBpR.Tune(Rate, SlotHzR, WhirQ);
            D.LastWhirHzR = SlotHzR;
        }
        const float WhirStepL = SlotHzL * Dt;
        const float WhirStepR = SlotHzR * Dt;
        const float WhirJitterCoef = ComputeOnePoleLpCoef(Rate, BrkMat.WhirJitterLpHz);
        const float WhirScale = T.bGT3 ? BA::WhirScaleGt3 : BA::WhirScaleEv;
        const float WhirGL = D.BrakeWhirGainL * WhirScale;
        const float WhirGR = D.BrakeWhirGainR * WhirScale;

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f;
            float BL = 0.f, BR = 0.f;
            if (BiteGL > TA::ActiveSampleEpsilon || GroanGL > TA::ActiveSampleEpsilon || WhirGL > TA::ActiveSampleEpsilon || LowGroanGL > TA::ActiveSampleEpsilon)
            {
                BL = SampleLoopLinearChannel(Bank->TrackBrakeBite, 0, D.BrakeBitePosL, BrkStep);
                D.DiscGroanLpL += GroanLpCoef * (BL - D.DiscGroanLpL);
                SideL += (BL - CeramicSubTrim * D.DiscGroanLpL) * BiteGL + D.DiscGroanLpL * GroanGL;
            }
            if (BiteGR > TA::ActiveSampleEpsilon || GroanGR > TA::ActiveSampleEpsilon || WhirGR > TA::ActiveSampleEpsilon || LowGroanGR > TA::ActiveSampleEpsilon)
            {
                BR = SampleLoopLinearChannel(Bank->TrackBrakeBite, 1, D.BrakeBitePosR, BrkStep * double(TS::BrakeRightDetune));
                D.DiscGroanLpR += GroanLpCoef * (BR - D.DiscGroanLpR);
                SideR += (BR - CeramicSubTrim * D.DiscGroanLpR) * BiteGR + D.DiscGroanLpR * GroanGR;
            }
            if (LowGroanGL > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.BrakeGroanStickLpL += GroanStickCoef * (Nz - D.BrakeGroanStickLpL);
                const float StickMod = 0.68f + 0.42f * FMath::Clamp(D.BrakeGroanStickLpL * 3.8f, -0.75f, 1.f);
                const float ExcL = BL * 1.15f + Nz * 0.65f;
                const float GrL = 0.80f * D.BrakeLowGroanBp0L.Tick(ExcL) + 0.55f * D.BrakeLowGroanBp1L.Tick(ExcL);
                SideL += FastTanh(GrL * TS::ModalDriveScale) * StickMod * LowGroanGL;
            }
            if (LowGroanGR > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.BrakeGroanStickLpR += GroanStickCoef * (Nz - D.BrakeGroanStickLpR);
                const float StickMod = 0.68f + 0.42f * FMath::Clamp(D.BrakeGroanStickLpR * 3.8f, -0.75f, 1.f);
                const float ExcR = BR * 1.15f + Nz * 0.65f;
                const float GrR = 0.80f * D.BrakeLowGroanBp0R.Tick(ExcR) + 0.55f * D.BrakeLowGroanBp1R.Tick(ExcR);
                SideR += FastTanh(GrR * TS::ModalDriveScale) * StickMod * LowGroanGR;
            }
            if (WhirGL > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.DiscWhirJitterLpL += WhirJitterCoef * (Nz - D.DiscWhirJitterLpL);
                const float JitL = FMath::Clamp(D.DiscWhirJitterLpL * 3.6f, -1.f, 1.f);
                D.DiscWhirPhaseL += WhirStepL * (1.f + TS::WhirJitterFmDepth * BrkMat.WhirJitterDepth * JitL);
                if (D.DiscWhirPhaseL >= 1.f) D.DiscWhirPhaseL -= 1.f;
                const float AirChop = (1.f - BrkMat.WhirSineDepth) + BrkMat.WhirSineDepth * FMath::Sin(2.f * UE_PI * D.DiscWhirPhaseL);
                SideL += D.DiscWhirBpL.Tick((0.65f * BL + 0.55f * Nz) * AirChop) * (WhirGL * TS::WhirOutScale);
            }
            if (WhirGR > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.DiscWhirJitterLpR += WhirJitterCoef * (Nz - D.DiscWhirJitterLpR);
                const float JitR = FMath::Clamp(D.DiscWhirJitterLpR * 3.6f, -1.f, 1.f);
                D.DiscWhirPhaseR += WhirStepR * (1.f + TS::WhirJitterFmDepth * BrkMat.WhirJitterDepth * JitR);
                if (D.DiscWhirPhaseR >= 1.f) D.DiscWhirPhaseR -= 1.f;
                const float AirChop = (1.f - BrkMat.WhirSineDepth) + BrkMat.WhirSineDepth * FMath::Sin(2.f * UE_PI * D.DiscWhirPhaseR);
                SideR += D.DiscWhirBpR.Tick((0.65f * BR + 0.55f * Nz) * AirChop) * (WhirGR * TS::WhirOutScale);
            }
            BrakeBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            BrakeBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }

    // Layer 2: Cast-Iron / Carbon-Ceramic Racing Brake Squeal (2.8-7.5 kHz)
    if (D.BrakeSquealGainL > TA::ActiveGainEpsilon || D.BrakeSquealGainR > TA::ActiveGainEpsilon)
    {
        const float TempL = (T.BrakeTempDen[0] > 1e-4f) ? (T.BrakeTempNum[0] / T.BrakeTempDen[0]) : TS::SquealTempRefC;
        const float TempR = (T.BrakeTempDen[1] > 1e-4f) ? (T.BrakeTempNum[1] / T.BrakeTempDen[1]) : TS::SquealTempRefC;
        const float WanderCoef = ComputeRateEnvCoef(T.SubDt, TS::SquealWanderRateHz);
        D.BrkSqWanderL += WanderCoef * (Rng.NextSigned() - D.BrkSqWanderL);
        D.BrkSqWanderR += WanderCoef * (Rng.NextSigned() - D.BrkSqWanderR);

        const float OverheatShiftL = BrkMat.SquealOverheatPitch * FMath::SmoothStep(BrkMat.SquealOverheatStartC, BrkMat.SquealOverheatFullC, TempL);
        const float OverheatShiftR = BrkMat.SquealOverheatPitch * FMath::SmoothStep(BrkMat.SquealOverheatStartC, BrkMat.SquealOverheatFullC, TempR);
        const float PitchDriftL = 1.f + FMath::Clamp((TempL - TS::SquealTempRefC) * TS::SquealTempDriftSlope, -0.05f, 0.07f)
            + OverheatShiftL + 0.04f * T.SpeedNorm + 0.022f * D.BrkSqWanderL;
        const float PitchDriftR = 1.f + FMath::Clamp((TempR - TS::SquealTempRefC) * TS::SquealTempDriftSlope, -0.05f, 0.07f)
            + OverheatShiftR + 0.04f * T.SpeedNorm + 0.022f * D.BrkSqWanderR;

        const float HzL0 = FMath::Clamp(BrkMat.SquealBaseHzL0 * PitchDriftL, TS::SquealHz0Min, TS::SquealHz0MaxL);
        const float HzL1 = FMath::Clamp(BrkMat.SquealBaseHzL1 * PitchDriftL, TS::SquealHz1Min, TS::SquealHz1Max);
        const float HzR0 = FMath::Clamp(BrkMat.SquealBaseHzR0 * PitchDriftR, TS::SquealHz0Min, TS::SquealHz0MaxR);
        const float HzR1 = FMath::Clamp(BrkMat.SquealBaseHzR1 * PitchDriftR, TS::SquealHz1Min, TS::SquealHz1Max);

        if (D.BrakeSquealGainL > 0.0003f && FMath::Abs(HzL0 - D.LastBrkSqHzL) > 12.f)
        {
            D.BrkSqBp0L.Tune(Rate, HzL0, BrkMat.SquealQ0);
            D.BrkSqBp1L.Tune(Rate, HzL1, BrkMat.SquealQ1);
            D.LastBrkSqHzL = HzL0;
        }
        if (D.BrakeSquealGainR > 0.0003f && FMath::Abs(HzR0 - D.LastBrkSqHzR) > 12.f)
        {
            D.BrkSqBp0R.Tune(Rate, HzR0, BrkMat.SquealQ0);
            D.BrkSqBp1R.Tune(Rate, HzR1, BrkMat.SquealQ1);
            D.LastBrkSqHzR = HzR0;
        }

        const float AspLpCoef = ComputeOnePoleLpCoef(Rate, 12.f + 8.f * T.SpeedNorm);
        const float SqGL = D.BrakeSquealGainL * BA::SquealMasterGain * (1.f - 0.55f * D.WetDiscFilm[0]);
        const float SqGR = D.BrakeSquealGainR * BA::SquealMasterGain * (1.f - 0.55f * D.WetDiscFilm[1]);

        for (int32 I = 0; I < Count; ++I)
        {
            float OutL = 0.f, OutR = 0.f;
            if (SqGL > 0.0003f)
            {
                const float Nz = Rng.NextSigned();
                D.BrkSqAsperityLpL += AspLpCoef * (Nz - D.BrkSqAsperityLpL);
                const float Asp = 0.72f + 0.28f * FMath::Clamp(D.BrkSqAsperityLpL * 3.5f, -1.f, 1.f);
                const float S = 0.68f * D.BrkSqBp0L.Tick(Nz) + 0.44f * D.BrkSqBp1L.Tick(Nz);
                OutL = FastTanh(S * TS::SquealDriveScale) * Asp * SqGL;
            }
            if (SqGR > 0.0003f)
            {
                const float Nz = Rng.NextSigned();
                D.BrkSqAsperityLpR += AspLpCoef * (Nz - D.BrkSqAsperityLpR);
                const float Asp = 0.72f + 0.28f * FMath::Clamp(D.BrkSqAsperityLpR * 3.5f, -1.f, 1.f);
                const float S = 0.68f * D.BrkSqBp0R.Tick(Nz) + 0.44f * D.BrkSqBp1R.Tick(Nz);
                OutR = FastTanh(S * TS::SquealDriveScale) * Asp * SqGR;
            }
            BrakeBus.BufL[I] += OutL * TA::SidePanMain + OutR * TA::SidePanCross;
            BrakeBus.BufR[I] += OutR * TA::SidePanMain + OutL * TA::SidePanCross;
        }
    }

    // Layer 4: High-Passed ABS Hydraulic Feedback (8-16 Hz)
    D.AbsDwellTimerL = FMath::Max(0.f, D.AbsDwellTimerL - T.SubDt);
    D.AbsDwellTimerR = FMath::Max(0.f, D.AbsDwellTimerR - T.SubDt);
    if (T.bAbsSideActive[0] || T.bAbsSideActive[1] || D.AbsTickEnvL > 0.001f || D.AbsTickEnvR > 0.001f
        || D.AbsModEnvL > 0.001f || D.AbsModEnvR > 0.001f)
    {
        const float AbsHzL = (TS::AbsBaseHz + TS::AbsDutySpanHz * T.AbsSideDuty[0]) * D.AbsPeriodScaleL;
        const float AbsHzR = (TS::AbsBaseHz + TS::AbsDutySpanHz * T.AbsSideDuty[1]) * D.AbsPeriodScaleR;
        const float CycleStepL = AbsHzL * Dt;
        const float CycleStepR = AbsHzR * Dt;
        const float TickDecay = FMath::Exp(-Dt / (T.bGT3 ? BA::AbsTickDecayGt3Sec : BA::AbsTickDecayEvSec));
        const float ModDecay  = FMath::Exp(-Dt / (T.bGT3 ? BA::AbsModDecayGt3Sec : BA::AbsModDecayEvSec));
        const float AbsHpCoef = ComputeOnePoleLpCoef(Rate, T.bGT3 ? BA::AbsHpGt3Hz : BA::AbsHpEvHz);

        const float TickGain = T.bGT3 ? BA::AbsTickGainGt3 : BA::AbsTickGainEv;
        const float LinkGain = T.bGT3 ? BA::AbsLinkGainGt3 : 0.f;
        const float ModDepth = T.bGT3 ? BA::AbsModDepthGt3 : BA::AbsModDepthEv;
        const float ModFloor = 1.f - ModDepth;
        const float JitterSpan = T.bGT3 ? TS::AbsJitterGt3 : TS::AbsJitterEv;
        const float DutyEnvL = FMath::SmoothStep(0.05f, 0.45f, T.AbsSideDuty[0]);
        const float DutyEnvR = FMath::SmoothStep(0.05f, 0.45f, T.AbsSideDuty[1]);

        if (T.bGT3 && T.bAbsSideActive[0] && T.bAbsSideActive[1] && FMath::Abs(T.AbsSideDuty[0] - T.AbsSideDuty[1]) < 0.08f)
        {
            const float TargetR = FMath::Fmod(D.AbsCyclePhaseL + TS::AbsPhaseOffsetGt3, 1.f);
            float Diff = TargetR - D.AbsCyclePhaseR;
            if (Diff > 0.5f) Diff -= 1.f;
            else if (Diff < -0.5f) Diff += 1.f;
            D.AbsCyclePhaseR = FMath::Fmod(D.AbsCyclePhaseR + Diff * 0.25f + 1.f, 1.f);
        }

        if (T.bAbsValveEdge[0] && D.AbsDwellTimerL <= 0.f && DutyEnvL > 0.001f)
        {
            D.AbsTickEnvL = DutyEnvL; D.AbsModEnvL = DutyEnvL;
            D.AbsCyclePhaseL = 0.f; D.AbsDwellTimerL = BA::AbsDwellSec;
            D.AbsPeriodScaleL = 1.f + JitterSpan * (Rng.NextUnit() - 0.5f);
        }
        if (T.bAbsValveEdge[1] && D.AbsDwellTimerR <= 0.f && DutyEnvR > 0.001f)
        {
            D.AbsTickEnvR = DutyEnvR; D.AbsModEnvR = DutyEnvR;
            D.AbsCyclePhaseR = T.bGT3 ? TS::AbsPhaseOffsetGt3 : TS::AbsPhaseOffsetEv;
            D.AbsDwellTimerR = BA::AbsDwellSec;
            D.AbsPeriodScaleR = 1.f + JitterSpan * (Rng.NextUnit() - 0.5f);
        }

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f;
            if (T.bAbsSideActive[0])
            {
                D.AbsCyclePhaseL += CycleStepL;
                if (D.AbsCyclePhaseL >= 1.f)
                {
                    D.AbsCyclePhaseL -= 1.f;
                    const float Amp = DutyEnvL * (0.90f + 0.20f * Rng.NextUnit());
                    D.AbsTickEnvL = Amp; D.AbsModEnvL = Amp;
                    D.AbsDwellTimerL = BA::AbsDwellSec;
                    D.AbsPeriodScaleL = 1.f + JitterSpan * (Rng.NextUnit() - 0.5f);
                }
            }
            if (T.bAbsSideActive[1])
            {
                D.AbsCyclePhaseR += CycleStepR;
                if (D.AbsCyclePhaseR >= 1.f)
                {
                    D.AbsCyclePhaseR -= 1.f;
                    const float Amp = DutyEnvR * (0.90f + 0.20f * Rng.NextUnit());
                    D.AbsTickEnvR = Amp; D.AbsModEnvR = Amp;
                    D.AbsDwellTimerR = BA::AbsDwellSec;
                    D.AbsPeriodScaleR = 1.f + JitterSpan * (Rng.NextUnit() - 0.5f);
                }
            }

            const float PressureModL = T.bAbsSideActive[0] ? (ModFloor + ModDepth * D.AbsModEnvL) : 1.f;
            const float PressureModR = T.bAbsSideActive[1] ? (ModFloor + ModDepth * D.AbsModEnvR) : 1.f;
            BrakeBus.BufL[I] *= PressureModL;
            BrakeBus.BufR[I] *= PressureModR;

            if (D.AbsTickEnvL > TA::ActiveSampleEpsilon || D.AbsModEnvL > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                float Raw = D.AbsTickBpL.Tick(Nz) * D.AbsTickEnvL * TickGain;
                if (LinkGain > 0.f) Raw += D.AbsLinkBpL.Tick(Nz) * D.AbsTickEnvL * LinkGain;
                D.AbsHpLpL += AbsHpCoef * (Raw - D.AbsHpLpL);
                SideL = Raw - D.AbsHpLpL;
                D.AbsTickEnvL *= TickDecay; D.AbsModEnvL *= ModDecay;
            }
            if (D.AbsTickEnvR > TA::ActiveSampleEpsilon || D.AbsModEnvR > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                float Raw = D.AbsTickBpR.Tick(Nz) * D.AbsTickEnvR * TickGain;
                if (LinkGain > 0.f) Raw += D.AbsLinkBpR.Tick(Nz) * D.AbsTickEnvR * LinkGain;
                D.AbsHpLpR += AbsHpCoef * (Raw - D.AbsHpLpR);
                SideR = Raw - D.AbsHpLpR;
                D.AbsTickEnvR *= TickDecay; D.AbsModEnvR *= ModDecay;
            }
            BrakeBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            BrakeBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }
}
}
