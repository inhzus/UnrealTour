#include "TourSound.h"

namespace TourSound
{
using namespace TourAudio;

void FVoice::RenderTiresAndBrakesSubBlock(int32 Count)
{
    const FRoad& Road = State.Road;
    const float Speed = FMath::Clamp(State.SpeedKph / 350.f, 0.f, 1.2f);
    const float Moving = Unit(State.SpeedKph * 0.11f);
    if (Moving <= 0.001f) return;

    const float Roll = Moving * (0.22f + 0.78f * FMath::Sqrt(FMath::Max(Speed, 0.f)));
    const float Hard = FMath::Max(Road.Contact - Road.Turf, 0.f);
    const float RateScale = 48000.f / Rate;

    FAudioBusStrip& TireBus = Mixer.Bus(EAudioBus::TiresAndSurface);
    FAudioBusStrip& BrakeBus = Mixer.Bus(EAudioBus::BrakesAndAssists);

    // 1) Asphalt tire-tread rolling bed -> TiresAndSurface.
    if (Hard > 0.001f)
    {
        const double RollStep = double(FMath::Clamp(0.75f + 0.60f * Speed, 0.70f, 1.45f)) * double(RateScale);
        const float G = Roll * Hard * 0.34f * 0.72f;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackTireRoll, TireRollPos, RollStep, L, R);
            TireBus.BufL[I] += L * G;
            TireBus.BufR[I] += R * G;
        }
    }

    // 2) Progressive tire scrub & slip-angle squeal -> TiresAndSurface.
    if (Road.Scrub > 0.002f)
    {
        const float ScrubAmt = FMath::SmoothStep(0.02f, 0.55f, Road.Scrub);
        const float SquealAmt = FMath::SmoothStep(0.28f, 0.95f, Road.Scrub);
        const double ScStep = double(FMath::Clamp(0.85f + 0.35f * Speed + 0.18f * Road.Scrub, 0.80f, 1.45f)) * double(RateScale);
        const double SqStep = double(FMath::Clamp(0.88f + 0.26f * Speed + 0.22f * Road.Scrub, 0.82f, 1.48f)) * double(RateScale);
        const float ScGain = Moving * ScrubAmt * 0.62f * 0.72f;
        const float SqGain = Moving * SquealAmt * 0.78f * 0.72f;
        const bool bPlaySqueal = (SquealAmt > 0.001f);
        for (int32 I = 0; I < Count; ++I)
        {
            float ScL = 0.f, ScR = 0.f, SqL = 0.f, SqR = 0.f;
            SampleLoopCubic(Bank->TrackTireScrub, TireScrubPos, ScStep, ScL, ScR);
            if (bPlaySqueal)
                SampleLoopCubic(Bank->TrackTireSqueal, TireSquealPos, SqStep, SqL, SqR);
            TireBus.BufL[I] += ScL * ScGain + SqL * SqGain;
            TireBus.BufR[I] += ScR * ScGain + SqR * SqGain;
        }
    }

    // 3) Serrated kerb rumble / thump (speed-locked rib cadence) -> TiresAndSurface.
    if (Road.Kerb > 0.001f)
    {
        const double KerbStep = double(FMath::Clamp(State.SpeedKph / 54.f, 0.35f, 3.2f)) * double(RateScale);
        const float G = Moving * Road.Kerb * (0.75f + 0.45f * Speed) * 1.15f * 0.72f;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackKerbRumble, KerbPos, KerbStep, L, R);
            TireBus.BufL[I] += L * G;
            TireBus.BufR[I] += R * G;
        }
    }

    // 4) Off-track grass/turf rolling rumble (strictly speed-gated) -> TiresAndSurface.
    const float TurfSpeed = FMath::SmoothStep(3.f, 22.f, State.SpeedKph);
    if (Road.Turf > 0.001f && TurfSpeed > 0.001f)
    {
        const double TurfStep = double(FMath::Clamp(0.70f + 0.55f * Speed, 0.68f, 1.35f)) * double(RateScale);
        const float SlipMod = 1.f + 0.35f * Unit(Road.TurfSlip);
        const float G = TurfSpeed * (0.38f + 0.62f * FMath::Sqrt(FMath::Max(Speed, 0.f))) * Road.Turf * SlipMod * 0.52f * 0.72f;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackGrassTurf, GrassPos, TurfStep, L, R);
            TireBus.BufL[I] += L * G;
            TireBus.BufR[I] += R * G;
        }
    }

    // 5) Distinct gravel trap texture (strictly speed-gated) -> TiresAndSurface.
    const float LooseSpeed = FMath::SmoothStep(4.f, 26.f, State.SpeedKph);
    if (Road.Loose > 0.001f && LooseSpeed > 0.001f)
    {
        const double GrStep = double(FMath::Clamp(0.80f + 0.55f * Speed, 0.75f, 1.50f)) * double(RateScale);
        const float G = LooseSpeed * (0.40f + 0.60f * FMath::Sqrt(FMath::Max(Speed, 0.f))) * Road.Loose * 0.92f * 0.72f;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackGravelLoose, GravelPos, GrStep, L, R);
            TireBus.BufL[I] += L * G;
            TireBus.BufR[I] += R * G;
        }
    }

    // 6) Cast-iron / carbon race brake bite & pad friction -> dedicated BrakesAndAssists bus!
    if (Road.BrakeLoad > 0.005f)
    {
        const double BrkStep = double(FMath::Clamp(0.80f + 0.45f * Speed, 0.75f, 1.35f)) * double(RateScale);
        const float G = Roll * Road.BrakeLoad * (0.24f + 0.42f * Speed) * 0.72f;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackBrakeBite, BrakePos, BrkStep, L, R);
            BrakeBus.BufL[I] += L * G;
            BrakeBus.BufR[I] += R * G;
        }
    }
}

void FVoice::RenderAeroWindSubBlock(int32 Count)
{
    const float V = FMath::Clamp(State.SpeedKph / 350.f, 0.f, 1.2f);
    if (V < 0.005f) return;

    const float RateScale = 48000.f / Rate;
    const double WindStep = double(FMath::Clamp(0.72f + 0.65f * V, 0.70f, 1.50f)) * double(RateScale);
    const float BaseGain = 0.58f * V * (0.55f + 0.85f * V) * (1.f + 0.22f * State.Hood);
    const float GustStep = Dt * (1.8f + 2.4f * V);

    FAudioBusStrip& WindBus = Mixer.Bus(EAudioBus::AeroWind);
    for (int32 I = 0; I < Count; ++I)
    {
        float WL = 0.f, WR = 0.f;
        SampleLoopCubic(Bank->TrackAeroWind, WindPos, WindStep, WL, WR);
        GustPhase += GustStep;
        if (GustPhase >= 1.f) GustPhase -= 1.f;
        const float Gust = 1.f + 0.14f * FMath::Sin(2.f * UE_PI * GustPhase);
        const float G = BaseGain * Gust;
        WindBus.BufL[I] += WL * G;
        WindBus.BufR[I] += WR * G;
    }
}
}
