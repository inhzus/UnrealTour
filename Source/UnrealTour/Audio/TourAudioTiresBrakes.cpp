#include "TourSound.h"

namespace TourAudio
{
static FORCEINLINE float SafeFinite(float V, float Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

static FORCEINLINE float ComputeScrubLpCoef(float SampleRate, float Brightness)
{
    // Brightness in [0..1] sweeps low-pass cutoff from 620 Hz (warm Stage 1 groan)
    // up to 4400 Hz (crisp Stage 2/3 chirp/howl & cold-slick bite).
    const float CutoffHz = FMath::Lerp(620.f, 4400.f, FMath::Clamp(Brightness, 0.f, 1.f));
    return 1.f - FMath::Exp(-2.f * UE_PI * CutoffHz / FMath::Max(SampleRate, 8000.f));
}
}

namespace TourSound
{
using namespace TourAudio;

void FVoice::RenderTiresAndBrakesLegacySubBlock(int32 Count)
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

void FVoice::RenderTiresAndBrakesSubBlock(int32 Count)
{
    if (!State.Wheel.bValid)
    {
        RenderTiresAndBrakesLegacySubBlock(Count);
        return;
    }

    const FWheelTelemetry& W = State.Wheel;
    FTiresBrakesDsp& D = TiresBrakes;

    const float SubDt = Dt * float(Count);
    const float SubFast = 1.f - FMath::Exp(-SubDt * 135.f); // ~7.4 ms snappy kerb/lockup/ABS tracking
    const float SubMed  = 1.f - FMath::Exp(-SubDt * 42.f);  // ~24 ms smooth tire/brake envelopes

    const float SpeedKph = FMath::Clamp(SafeFinite(State.SpeedKph, 0.f), 0.f, 380.f);
    const float SpeedMps = SpeedKph * (1.f / 3.6f);
    const float SpeedNorm = FMath::Clamp(SpeedKph / 350.f, 0.f, 1.2f);
    const float Moving = Unit(SpeedKph * 0.11f);
    const float MovingBrake = FMath::SmoothStep(0.8f, 6.f, SpeedKph);
    const float TurfSpeed = FMath::SmoothStep(3.f, 22.f, SpeedKph);
    const float LooseSpeed = FMath::SmoothStep(4.f, 26.f, SpeedKph);
    const float RateScale = 48000.f / Rate;
    const bool bGT3 = (State.Profile == EVehicleProfile::GT3_V10);

    // Compound signature: 0=GT3 Racing Slick (sharp bite), 1=SU7 Road Sport (broader), 2=Wet Inter.
    const uint8 Compound = (W.CompoundKind <= 2u) ? W.CompoundKind : (bGT3 ? 0u : 1u);
    const float CompoundPitchMul = (Compound == 0u) ? 1.08f : ((Compound == 2u) ? 1.03f : 0.93f);
    const float CompoundSquealMul = (Compound == 0u) ? 1.12f : ((Compound == 2u) ? 0.86f : 0.92f);
    const float CompoundScrubMul  = (Compound == 0u) ? 0.95f : 1.12f;

    // Per-side (0=Left: FL+RL, 1=Right: FR+RR) aggregated targets & weighted timbre metrics.
    float TargetRoll[2] = {0.f, 0.f};
    float TargetScrub[2] = {0.f, 0.f};
    float TargetSqueal[2] = {0.f, 0.f};
    float TargetLockup[2] = {0.f, 0.f};
    float TargetKerb[2] = {0.f, 0.f};
    float TargetGrass[2] = {0.f, 0.f};
    float TargetGravel[2] = {0.f, 0.f};
    float TargetWetSpray[2] = {0.f, 0.f};

    float PitchNum[2] = {0.f, 0.f}, PitchDen[2] = {0.f, 0.f};
    float BrightNum[2] = {0.f, 0.f}, BrightDen[2] = {0.f, 0.f};
    float LockFreqNum[2] = {0.f, 0.f}, LockFreqDen[2] = {0.f, 0.f};

    float TargetBrakeBite[2] = {0.f, 0.f};
    float TargetBrakeGroan[2] = {0.f, 0.f};
    float TargetBrakeSqueal[2] = {0.f, 0.f};
    float TargetBrakeWhir[2] = {0.f, 0.f};
    float BrakeTempNum[2] = {0.f, 0.f}, BrakeTempDen[2] = {0.f, 0.f};

    bool bAbsSideActive[2] = {false, false};
    float AbsSideDuty[2] = {0.f, 0.f};
    bool bAbsValveEdge[2] = {false, false};

    const float GlobalWet = Unit(SafeFinite(W.Wetness, 0.f));
    const float MaxBrkFrontNm = (W.MaxBrakeTorqueNm[0] > 200.f) ? W.MaxBrakeTorqueNm[0] : (bGT3 ? 3800.f : 4500.f);
    const float MaxBrkRearNm  = (W.MaxBrakeTorqueNm[1] > 200.f) ? W.MaxBrakeTorqueNm[1] : (bGT3 ? 2100.f : 2400.f);

    for (int32 I = 0; I < NumWheels; ++I)
    {
        const int32 Side = (I & 1); // 0=Left (FL,RL), 1=Right (FR,RR)
        const bool bFront = (I < 2);

        const float NomLoadN = (W.NominalLoadN[I] > 100.f) ? W.NominalLoadN[I] : (bGT3 ? 3500.f : 6000.f);
        const float LoadN = FMath::Max(SafeFinite(W.LoadN[I], 0.f), 0.f);
        const float LoadRatio = FMath::Clamp(LoadN / NomLoadN, 0.f, 2.5f);
        const float LoadW = (LoadRatio > 0.002f) ? (0.5f * FMath::Sqrt(LoadRatio)) : 0.f;

        if (LoadW > 0.f && Moving > 0.001f)
        {
            const int8 Surf = W.SurfaceKind[I];
            float KerbW = Unit(SafeFinite(W.KerbFraction[I], 0.f));
            if (Surf == 2) KerbW = FMath::Max(KerbW, 0.85f);
            const float HeightM = FMath::Clamp(SafeFinite(W.HeightRangeM[I], 0.f), 0.f, 0.08f);
            const float KerbRelief = 1.f + 4.5f * FMath::Min(HeightM, 0.06f);

            float GravelW = Unit(SafeFinite(W.GravelFraction[I], 0.f));
            if (Surf == 4) GravelW = FMath::Max(GravelW, Unit(1.f - KerbW));
            float GrassW = Unit(SafeFinite(W.GrassFraction[I], 0.f));
            if (Surf == 3) GrassW = FMath::Max(GrassW, Unit(1.f - KerbW - GravelW));
            if (Surf == 0 || Surf == 1)
            {
                GravelW = 0.f;
                if (GrassW < 0.01f) GrassW = 0.f;
            }
            const float SoftW = Unit(GrassW + GravelW);
            const float HardW = Unit(1.f - SoftW);

            float WheelWet = FMath::Max(GlobalWet, Unit(SafeFinite(W.WheelWetness[I], 0.f)));
            if (Surf == 1) WheelWet = FMath::Max(WheelWet, 0.65f);

            // 1) Decoupled MF6.2 Lateral Slip: 3-Stage Audible Progression
            //    Stage 1 (0.55-0.85x): approaching-limit low rubber groan
            //    Stage 2 (0.85-1.05x): at-peak elastic chirp
            //    Stage 3 (> 1.05x):    over-peak howling slide
            const float SlipDeg = FMath::RadiansToDegrees(FMath::Abs(SafeFinite(W.SlipAngleRad[I], 0.f)));
            const float AlphaPeak = FMath::Clamp(SafeFinite(W.EffectiveAlphaPeakDeg[I], 7.16f), 2.5f, 18.f);
            const float AlphaNorm = SlipDeg / AlphaPeak;

            const float Stage1Groan = FMath::SmoothStep(0.35f, 0.82f, AlphaNorm);
            const float Stage2Chirp = FMath::SmoothStep(0.78f, 1.02f, AlphaNorm);
            const float Stage3Howl  = FMath::SmoothStep(1.02f, 1.40f, AlphaNorm);

            // 2) Signed Longitudinal Slip: heavy brake-lockup howl vs rear-axle throttle wheelspin scrub
            const float SignedKappa = FMath::Clamp(SafeFinite(W.SlipRatio[I], 0.f), -1.5f, 1.5f);
            const float NegSlip = FMath::Max(-SignedKappa, 0.f);
            const float PosSlip = FMath::Max(SignedKappa, 0.f);

            const float LockupAmt = (W.bWheelLocked[I] != 0u)
                ? FMath::Max(0.95f, FMath::SmoothStep(0.12f, 0.48f, NegSlip))
                : FMath::SmoothStep(0.12f, 0.50f, NegSlip);
            const float SpinAmt = (W.bWheelSpinning[I] != 0u)
                ? FMath::Max(0.82f, FMath::SmoothStep(0.08f, 0.36f, PosSlip))
                : FMath::SmoothStep(0.08f, 0.38f, PosSlip);

            // 3) Load, MF6.2 3-Zone/Flash Thermal, Compound & Wetness Shaping
            const float TIn  = SafeFinite(W.TireTempInnerC[I], 85.f);
            const float TMid = SafeFinite(W.TireTempMidC[I], 85.f);
            const float TOut = SafeFinite(W.TireTempOuterC[I], 85.f);
            const float TFl  = SafeFinite(W.TireFlashTempC[I], 85.f);
            const float EffTempC = 0.65f * ((TIn + TMid + TOut) * (1.f / 3.f)) + 0.35f * TFl;

            const float TempPitchMul = 1.f + FMath::Clamp((85.f - EffTempC) * 0.0014f, -0.10f, 0.08f);
            const float LoadPitchMul = 1.f - 0.045f * FMath::Clamp(LoadRatio - 1.f, -0.7f, 1.4f);
            const float AxlePitchMul = bFront ? 1.07f : 0.90f; // Front sharper, Rear meatier/deeper
            const float WetSquealDamp = 1.f - 0.45f * WheelWet;
            const float WetPitchMul = 1.f + 0.08f * WheelWet;
            const float WheelPitch = CompoundPitchMul * TempPitchMul * LoadPitchMul * AxlePitchMul * WetPitchMul;

            // Brightness progresses cleanly across Stage 1 (warm low groan) -> Stage 2 (crisp chirp) -> Stage 3 / Lockup (bright howl).
            const float TempBright = FMath::Clamp((95.f - EffTempC) * 0.003f, -0.18f, 0.16f);
            const float AxleBright = bFront ? 0.10f : -0.08f;
            const float SlipBright = FMath::Clamp(
                0.20f + 0.42f * Stage2Chirp + 0.34f * Stage3Howl + 0.38f * LockupAmt + 0.14f * SpinAmt + TempBright + AxleBright,
                0.08f, 1.f);

            const float RollMul = Moving * (0.22f + 0.78f * FMath::Sqrt(FMath::Max(SpeedNorm, 0.f)));
            TargetRoll[Side] += LoadW * HardW * RollMul;

            const float SpinWeight = bFront ? 0.48f : 0.96f; // Rear axle throttle wheelspin scrub stands out cleanly
            const float ScrubDrive = (0.58f * Stage1Groan + 0.28f * Stage2Chirp + 0.24f * Stage3Howl
                + SpinWeight * SpinAmt + 0.62f * LockupAmt) * CompoundScrubMul;
            const float SquealDrive = (0.34f * Stage2Chirp + 0.72f * Stage3Howl
                + 1.08f * LockupAmt + 0.46f * FMath::SmoothStep(0.16f, 0.50f, SpinAmt)) * CompoundSquealMul * WetSquealDamp;
            const float LockupDrive = (LockupAmt + 0.34f * Stage3Howl) * CompoundSquealMul * WetSquealDamp;

            const float ScrubW = LoadW * HardW * Moving * FMath::Min(ScrubDrive, 1.45f);
            const float SquealW = LoadW * HardW * Moving * FMath::Min(SquealDrive, 1.55f);
            const float LockW = LoadW * HardW * Moving * FMath::Min(LockupDrive, 1.45f);

            TargetScrub[Side]  += ScrubW;
            TargetSqueal[Side] += SquealW;
            TargetLockup[Side] += LockW;

            const float ActivityW = ScrubW + SquealW + LockW + 0.001f * LoadW;
            PitchNum[Side]  += WheelPitch * ActivityW;
            PitchDen[Side]  += ActivityW;
            BrightNum[Side] += SlipBright * ActivityW;
            BrightDen[Side] += ActivityW;

            if (LockW > 0.001f)
            {
                const float BaseLockHz = (bFront ? 910.f : 760.f) * CompoundPitchMul * TempPitchMul * LoadPitchMul
                    * (0.92f + 0.18f * SpeedNorm);
                LockFreqNum[Side] += BaseLockHz * LockW;
                LockFreqDen[Side] += LockW;
            }

            // Surface layers driven strictly from real surface classification (NO 207/320cm guesses!)
            TargetKerb[Side] += LoadW * KerbW * KerbRelief * Moving * (0.75f + 0.45f * SpeedNorm);

            const float OffSlipMod = 1.f + 0.32f * Unit(AlphaNorm * 0.5f + FMath::Abs(SignedKappa));
            TargetGrass[Side] += LoadW * GrassW * TurfSpeed * (0.38f + 0.62f * FMath::Sqrt(FMath::Max(SpeedNorm, 0.f))) * OffSlipMod;
            TargetGravel[Side] += LoadW * GravelW * LooseSpeed * (0.40f + 0.60f * FMath::Sqrt(FMath::Max(SpeedNorm, 0.f))) * OffSlipMod;

            if (WheelWet > 0.01f && HardW > 0.01f)
            {
                TargetWetSpray[Side] += LoadW * HardW * WheelWet * Moving * FMath::Pow(FMath::Max(SpeedNorm, 0.001f), 1.25f);
            }
        }

        // 4) Multi-Layer GT3 & SU7 Brake Audio: strictly driven by actual BrakeFrictionTorqueNm!
        //    When BrakeFrictionTorqueNm == 0 (e.g. SU7 Ultra pure EV regenerative braking), ALL
        //    friction brake layers remain strictly silent (0.0) regardless of BrakePedal!
        const float FricTq = FMath::Max(SafeFinite(W.BrakeFrictionTorqueNm[I], 0.f), 0.f);
        if (FricTq > 1.f && MovingBrake > 0.001f)
        {
            const float MaxTq = bFront ? MaxBrkFrontNm : MaxBrkRearNm;
            const float FricLoad = FMath::Clamp(FricTq / MaxTq, 0.f, 1.4f);
            const float PresBar = FMath::Max(SafeFinite(W.BrakePressureBar[I], 0.f), 0.f);
            const float PresNorm = (PresBar > 0.5f) ? FMath::Clamp(PresBar / 120.f, 0.f, 1.25f) : FricLoad;
            const float AxleW = bFront ? 0.62f : 0.38f;
            const float DiscTempC = FMath::Max(SafeFinite(W.BrakeDiscTempC[I], 40.f), SafeFinite(W.BrakePadTempC[I], 40.f));

            const float BiteAmt = AxleW * FricLoad * MovingBrake * (0.44f + 0.56f * FMath::Sqrt(FMath::Max(SpeedNorm, 0.f)));
            TargetBrakeBite[Side] += BiteAmt;
            TargetBrakeGroan[Side] += AxleW * FMath::SmoothStep(0.32f, 0.95f, FricLoad) * MovingBrake;
            TargetBrakeWhir[Side] += AxleW * FMath::SmoothStep(0.18f, 0.78f, FricLoad) * FMath::SmoothStep(18.f, 65.f, SpeedKph);

            // GT3 Racing Brake Squeal (2.8-7.5 kHz):
            // Light-to-medium line pressure (~12-58%) + warm/hot disc/pad (>= 150-180 C),
            // tapering naturally through trail-braking and heavy stomp without ear fatigue.
            const float TempGate = FMath::SmoothStep(135.f, 205.f, DiscTempC) * (1.f - 0.22f * FMath::SmoothStep(650.f, 840.f, DiscTempC));
            const float PressWindow = FMath::SmoothStep(0.06f, 0.16f, PresNorm) * (1.f - 0.72f * FMath::SmoothStep(0.52f, 0.88f, PresNorm));
            const float SpeedWindow = FMath::SmoothStep(8.f, 28.f, SpeedKph) * (1.f - 0.28f * FMath::SmoothStep(195.f, 290.f, SpeedKph));
            const float RacePadScale = bGT3 ? 1.0f : (0.14f * FMath::SmoothStep(280.f, 420.f, DiscTempC));
            const float SquealAmt = AxleW * RacePadScale * TempGate * PressWindow * SpeedWindow;
            TargetBrakeSqueal[Side] += SquealAmt;
            if (SquealAmt > 0.001f)
            {
                BrakeTempNum[Side] += DiscTempC * SquealAmt;
                BrakeTempDen[Side] += SquealAmt;
            }
        }

        // Bosch M5 ABS Solenoid Chatter telemetry (synced to bBrakeAbsActive, BrakeAbsDuty, ValveState).
        const float WheelAbsDuty = Unit(SafeFinite(W.BrakeAbsDuty[I], 0.f));
        const uint8 ValveNow = (W.BrakeAbsValveState[I] <= 2u) ? W.BrakeAbsValveState[I] : 0u;
        const bool bWheelAbsOn = (WheelAbsDuty > 0.04f) || (W.bBrakeAbsActive && (ValveNow != 0u || FricTq > 1.f));
        if (bWheelAbsOn && SpeedKph > 4.f)
        {
            bAbsSideActive[Side] = true;
            AbsSideDuty[Side] = FMath::Max(AbsSideDuty[Side], WheelAbsDuty);
            if ((ValveNow == 2u && D.PrevValveState[I] != 2u) || (ValveNow == 0u && D.PrevValveState[I] == 2u))
            {
                bAbsValveEdge[Side] = true;
            }
        }
        D.PrevValveState[I] = ValveNow;
    }

    // Fallback when global bBrakeAbsActive is asserted without per-wheel duties populated.
    if (W.bBrakeAbsActive && SpeedKph > 4.f && !bAbsSideActive[0] && !bAbsSideActive[1])
    {
        bAbsSideActive[0] = bAbsSideActive[1] = true;
        AbsSideDuty[0] = AbsSideDuty[1] = 0.55f;
    }
    for (int32 S = 0; S < 2; ++S)
    {
        if (bAbsSideActive[S] && AbsSideDuty[S] < 0.10f)
            AbsSideDuty[S] = 0.45f;
    }

    // Smooth per-side envelopes once per 32-sample sub-block.
    D.RollGainL       += SubMed  * (TargetRoll[0]       - D.RollGainL);
    D.RollGainR       += SubMed  * (TargetRoll[1]       - D.RollGainR);
    D.ScrubGainL      += SubFast * (TargetScrub[0]      - D.ScrubGainL);
    D.ScrubGainR      += SubFast * (TargetScrub[1]      - D.ScrubGainR);
    D.SquealGainL     += SubFast * (TargetSqueal[0]     - D.SquealGainL);
    D.SquealGainR     += SubFast * (TargetSqueal[1]     - D.SquealGainR);
    D.LockupGainL     += SubFast * (TargetLockup[0]     - D.LockupGainL);
    D.LockupGainR     += SubFast * (TargetLockup[1]     - D.LockupGainR);
    D.KerbGainL       += SubFast * (TargetKerb[0]       - D.KerbGainL);
    D.KerbGainR       += SubFast * (TargetKerb[1]       - D.KerbGainR);
    D.GrassGainL      += SubMed  * (TargetGrass[0]      - D.GrassGainL);
    D.GrassGainR      += SubMed  * (TargetGrass[1]      - D.GrassGainR);
    D.GravelGainL     += SubMed  * (TargetGravel[0]     - D.GravelGainL);
    D.GravelGainR     += SubMed  * (TargetGravel[1]     - D.GravelGainR);
    D.WetSprayGainL   += SubMed  * (TargetWetSpray[0]   - D.WetSprayGainL);
    D.WetSprayGainR   += SubMed  * (TargetWetSpray[1]   - D.WetSprayGainR);

    D.BrakeBiteGainL  += SubFast * (TargetBrakeBite[0]  - D.BrakeBiteGainL);
    D.BrakeBiteGainR  += SubFast * (TargetBrakeBite[1]  - D.BrakeBiteGainR);
    D.BrakeGroanGainL += SubMed  * (TargetBrakeGroan[0] - D.BrakeGroanGainL);
    D.BrakeGroanGainR += SubMed  * (TargetBrakeGroan[1] - D.BrakeGroanGainR);
    D.BrakeSquealGainL += SubMed * (TargetBrakeSqueal[0] - D.BrakeSquealGainL);
    D.BrakeSquealGainR += SubMed * (TargetBrakeSqueal[1] - D.BrakeSquealGainR);
    D.BrakeWhirGainL  += SubMed  * (TargetBrakeWhir[0]  - D.BrakeWhirGainL);
    D.BrakeWhirGainR  += SubMed  * (TargetBrakeWhir[1]  - D.BrakeWhirGainR);

    // Stereo chassis-grounded pan weights: ~12.6 dB separation on single-side events while
    // symmetric 4-wheel events sum naturally to full stereo width.
    constexpr float PanMain = 0.94f;
    constexpr float PanCross = 0.22f;
    constexpr float PanKerbMain = 0.96f;
    constexpr float PanKerbCross = 0.18f;

    FAudioBusStrip& TireBus = Mixer.Bus(EAudioBus::TiresAndSurface);
    FAudioBusStrip& BrakeBus = Mixer.Bus(EAudioBus::BrakesAndAssists);

    // =========================================================================
    // TIRES & SURFACE BUS (Stereo Per-Axle / Per-Wheel)
    // =========================================================================

    // 1) Asphalt tire-tread rolling bed (stereo L/R weighted by per-side hard-surface load).
    if (D.RollGainL > 0.0008f || D.RollGainR > 0.0008f)
    {
        const double StepL = double(FMath::Clamp(0.75f + 0.60f * SpeedNorm, 0.70f, 1.45f)) * double(RateScale);
        const double StepR = StepL * 1.007;
        const float GL = D.RollGainL * 0.24f;
        const float GR = D.RollGainR * 0.24f;
        for (int32 I = 0; I < Count; ++I)
        {
            float SL = 0.f, Tmp = 0.f, SR = 0.f;
            if (GL > 0.0005f) SampleLoopCubic(Bank->TrackTireRoll, D.TireRollPosL, StepL, SL, Tmp);
            if (GR > 0.0005f) SampleLoopCubic(Bank->TrackTireRoll, D.TireRollPosR, StepR, Tmp, SR);
            const float OutL = SL * GL;
            const float OutR = SR * GR;
            TireBus.BufL[I] += OutL * PanMain + OutR * PanCross;
            TireBus.BufR[I] += OutR * PanMain + OutL * PanCross;
        }
    }

    // 2) Stereo Tire Scrub (Stage 1 groan + rear wheelspin) & Slip-Angle Squeal (Stage 2 chirp + Stage 3 howl + lockup).
    const bool bRunScrub = (D.ScrubGainL > 0.0008f || D.ScrubGainR > 0.0008f);
    const bool bRunSqueal = (D.SquealGainL > 0.0008f || D.SquealGainR > 0.0008f);
    const bool bRunLockup = (D.LockupGainL > 0.0008f || D.LockupGainR > 0.0008f);
    if (bRunScrub || bRunSqueal || bRunLockup)
    {
        const float PitchL = (PitchDen[0] > 1e-4f) ? (PitchNum[0] / PitchDen[0]) : CompoundPitchMul;
        const float PitchR = (PitchDen[1] > 1e-4f) ? (PitchNum[1] / PitchDen[1]) : CompoundPitchMul;
        const float BrightL = (BrightDen[0] > 1e-4f) ? (BrightNum[0] / BrightDen[0]) : 0.4f;
        const float BrightR = (BrightDen[1] > 1e-4f) ? (BrightNum[1] / BrightDen[1]) : 0.4f;

        const double ScStepL = double(FMath::Clamp((0.82f + 0.30f * SpeedNorm) * PitchL, 0.72f, 1.55f)) * double(RateScale);
        const double ScStepR = double(FMath::Clamp((0.82f + 0.30f * SpeedNorm) * PitchR, 0.72f, 1.55f)) * double(RateScale);
        const double SqStepL = double(FMath::Clamp((0.86f + 0.24f * SpeedNorm + 0.14f * D.SquealGainL) * PitchL, 0.76f, 1.62f)) * double(RateScale);
        const double SqStepR = double(FMath::Clamp((0.86f + 0.24f * SpeedNorm + 0.14f * D.SquealGainR) * PitchR, 0.76f, 1.62f)) * double(RateScale);

        const float ScrubLpCoefL = ComputeScrubLpCoef(Rate, BrightL);
        const float ScrubLpCoefR = ComputeScrubLpCoef(Rate, BrightR);

        const float ScGL = D.ScrubGainL * 0.46f;
        const float ScGR = D.ScrubGainR * 0.46f;
        const float SqGL = D.SquealGainL * 0.58f;
        const float SqGR = D.SquealGainR * 0.58f;

        // Stick-slip lockup howl resonator parameters (makes 100% locked tire unmistakable!).
        const float LockHzL = (LockFreqDen[0] > 1e-4f) ? (LockFreqNum[0] / LockFreqDen[0]) : (880.f * CompoundPitchMul);
        const float LockHzR = (LockFreqDen[1] > 1e-4f) ? (LockFreqNum[1] / LockFreqDen[1]) : (905.f * CompoundPitchMul);
        const float LockStepL = FMath::Clamp(LockHzL, 520.f, 1450.f) * Dt;
        const float LockStepR = FMath::Clamp(LockHzR * 1.023f, 520.f, 1450.f) * Dt;
        const float FlutStepL = (22.f + 14.f * SpeedNorm) * Dt;
        const float FlutStepR = (24.5f + 14.f * SpeedNorm) * Dt;
        const float LkGL = D.LockupGainL * 0.28f;
        const float LkGR = D.LockupGainR * 0.28f;

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f;
            float Tmp = 0.f;

            if (ScGL > 0.0005f)
            {
                float RawL = 0.f;
                SampleLoopCubic(Bank->TrackTireScrub, D.TireScrubPosL, ScStepL, RawL, Tmp);
                D.ScrubLpL += ScrubLpCoefL * (RawL - D.ScrubLpL);
                SideL += D.ScrubLpL * ScGL;
            }
            if (ScGR > 0.0005f)
            {
                float RawR = 0.f;
                SampleLoopCubic(Bank->TrackTireScrub, D.TireScrubPosR, ScStepR, Tmp, RawR);
                D.ScrubLpR += ScrubLpCoefR * (RawR - D.ScrubLpR);
                SideR += D.ScrubLpR * ScGR;
            }

            if (SqGL > 0.0005f)
            {
                float SqL = 0.f;
                SampleLoopCubic(Bank->TrackTireSqueal, D.TireSquealPosL, SqStepL, SqL, Tmp);
                SideL += SqL * SqGL;
            }
            if (SqGR > 0.0005f)
            {
                float SqR = 0.f;
                SampleLoopCubic(Bank->TrackTireSqueal, D.TireSquealPosR, SqStepR, Tmp, SqR);
                SideR += SqR * SqGR;
            }

            if (LkGL > 0.0005f)
            {
                D.LockFlutterPhaseL += FlutStepL;
                if (D.LockFlutterPhaseL >= 1.f) D.LockFlutterPhaseL -= 1.f;
                const float FlutL = 0.72f + 0.28f * FMath::Sin(2.f * UE_PI * D.LockFlutterPhaseL);
                D.LockPhaseL += LockStepL * (1.f + 0.015f * FlutL);
                if (D.LockPhaseL >= 1.f) D.LockPhaseL -= 1.f;
                const float P = 2.f * UE_PI * D.LockPhaseL;
                const float HowlL = (0.68f * FMath::Sin(P) + 0.34f * FMath::Sin(P * 1.498f) + 0.16f * Rng.NextSigned()) * FlutL;
                SideL += HowlL * LkGL;
            }
            if (LkGR > 0.0005f)
            {
                D.LockFlutterPhaseR += FlutStepR;
                if (D.LockFlutterPhaseR >= 1.f) D.LockFlutterPhaseR -= 1.f;
                const float FlutR = 0.72f + 0.28f * FMath::Sin(2.f * UE_PI * D.LockFlutterPhaseR);
                D.LockPhaseR += LockStepR * (1.f + 0.015f * FlutR);
                if (D.LockPhaseR >= 1.f) D.LockPhaseR -= 1.f;
                const float P = 2.f * UE_PI * D.LockPhaseR;
                const float HowlR = (0.68f * FMath::Sin(P) + 0.34f * FMath::Sin(P * 1.498f) + 0.16f * Rng.NextSigned()) * FlutR;
                SideR += HowlR * LkGR;
            }

            TireBus.BufL[I] += SideL * PanMain + SideR * PanCross;
            TireBus.BufR[I] += SideR * PanMain + SideL * PanCross;
        }
    }

    // 3) Stereo Kerb Strikes (locked to real survey rib pitch & 3D HeightRangeM impact relief).
    if (D.KerbGainL > 0.0008f || D.KerbGainR > 0.0008f)
    {
        const float RibPitchM = FMath::Clamp(SafeFinite(W.KerbRibPitchM, 0.667f), 0.25f, 1.50f);
        // TrackKerbRumble nominal cadence = 30 ribs/sec at Step=1.0 -> lock directly to SpeedMps / RibPitchM.
        const double KerbStep = double(FMath::Clamp((SpeedMps / RibPitchM) / 30.f, 0.35f, 3.4f)) * double(RateScale);
        const float GL = D.KerbGainL * 0.88f;
        const float GR = D.KerbGainR * 0.88f;
        for (int32 I = 0; I < Count; ++I)
        {
            float KL = 0.f, KR = 0.f, Tmp = 0.f;
            if (GL > 0.0005f) SampleLoopCubic(Bank->TrackKerbRumble, D.KerbPosL, KerbStep, KL, Tmp);
            if (GR > 0.0005f) SampleLoopCubic(Bank->TrackKerbRumble, D.KerbPosR, KerbStep * 1.012, Tmp, KR);
            const float OutL = KL * GL;
            const float OutR = KR * GR;
            TireBus.BufL[I] += OutL * PanKerbMain + OutR * PanKerbCross;
            TireBus.BufR[I] += OutR * PanKerbMain + OutL * PanKerbCross;
        }
    }

    // 4) Stereo Real-Surface Grass / Turf Rolling Rumble (strictly speed-gated, warm low-mid).
    if (D.GrassGainL > 0.0008f || D.GrassGainR > 0.0008f)
    {
        const double TurfStep = double(FMath::Clamp(0.70f + 0.55f * SpeedNorm, 0.68f, 1.35f)) * double(RateScale);
        const float GL = D.GrassGainL * 0.42f;
        const float GR = D.GrassGainR * 0.42f;
        for (int32 I = 0; I < Count; ++I)
        {
            float TL = 0.f, TR = 0.f, Tmp = 0.f;
            if (GL > 0.0005f) SampleLoopCubic(Bank->TrackGrassTurf, D.GrassPosL, TurfStep, TL, Tmp);
            if (GR > 0.0005f) SampleLoopCubic(Bank->TrackGrassTurf, D.GrassPosR, TurfStep * 1.015, Tmp, TR);
            const float OutL = TL * GL;
            const float OutR = TR * GR;
            TireBus.BufL[I] += OutL * PanMain + OutR * PanCross;
            TireBus.BufR[I] += OutR * PanMain + OutL * PanCross;
        }
    }

    // 5) Stereo Real-Surface Gravel Trap + Enriched 1.5-6 kHz Pebble-Ping Wheelwell Chatter!
    if (D.GravelGainL > 0.0008f || D.GravelGainR > 0.0008f || D.PingEnvL > 0.001f || D.PingEnvR > 0.001f)
    {
        const double GrStep = double(FMath::Clamp(0.80f + 0.55f * SpeedNorm, 0.75f, 1.50f)) * double(RateScale);
        const float GL = D.GravelGainL * 0.72f;
        const float GR = D.GravelGainR * 0.72f;

        // Trigger crisp stochastic 1.8-5.6 kHz carbon/wheelwell stone pings proportional to gravel load & speed.
        const float PingRateBase = (28.f + 95.f * SpeedNorm) * SubDt;
        if (D.GravelGainL > 0.03f && D.PingEnvL < 0.25f && Rng.NextUnit() < PingRateBase * FMath::Min(D.GravelGainL * 1.5f, 1.f))
        {
            D.PingEnvL = (0.35f + 0.65f * Rng.NextUnit()) * FMath::Min(D.GravelGainL, 1.1f);
            D.PingFreqL = 1850.f + 3750.f * Rng.NextUnit();
            D.PingDecayL = FMath::Exp(-Dt / (0.0016f + 0.0032f * Rng.NextUnit()));
            D.PingPhaseL = 0.f;
        }
        if (D.GravelGainR > 0.03f && D.PingEnvR < 0.25f && Rng.NextUnit() < PingRateBase * FMath::Min(D.GravelGainR * 1.5f, 1.f))
        {
            D.PingEnvR = (0.35f + 0.65f * Rng.NextUnit()) * FMath::Min(D.GravelGainR, 1.1f);
            D.PingFreqR = 1850.f + 3750.f * Rng.NextUnit();
            D.PingDecayR = FMath::Exp(-Dt / (0.0016f + 0.0032f * Rng.NextUnit()));
            D.PingPhaseR = 0.f;
        }
        const float PingStepL = D.PingFreqL * Dt;
        const float PingStepR = D.PingFreqR * Dt;

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f, Tmp = 0.f;
            if (GL > 0.0005f)
            {
                float SampleL = 0.f;
                SampleLoopCubic(Bank->TrackGravelLoose, D.GravelPosL, GrStep, SampleL, Tmp);
                SideL += SampleL * GL;
            }
            if (GR > 0.0005f)
            {
                float SampleR = 0.f;
                SampleLoopCubic(Bank->TrackGravelLoose, D.GravelPosR, GrStep * 1.018, Tmp, SampleR);
                SideR += SampleR * GR;
            }
            if (D.PingEnvL > 0.0005f)
            {
                D.PingPhaseL += PingStepL;
                if (D.PingPhaseL >= 1.f) D.PingPhaseL -= 1.f;
                SideL += FMath::Sin(2.f * UE_PI * D.PingPhaseL) * D.PingEnvL * 0.24f;
                D.PingEnvL *= D.PingDecayL;
            }
            if (D.PingEnvR > 0.0005f)
            {
                D.PingPhaseR += PingStepR;
                if (D.PingPhaseR >= 1.f) D.PingPhaseR -= 1.f;
                SideR += FMath::Sin(2.f * UE_PI * D.PingPhaseR) * D.PingEnvR * 0.24f;
                D.PingEnvR *= D.PingDecayR;
            }
            TireBus.BufL[I] += SideL * PanMain + SideR * PanCross;
            TireBus.BufR[I] += SideR * PanMain + SideL * PanCross;
        }
    }

    // 6) Wet-Asphalt Hiss / Water Spray Layer (2.0-7.2 kHz speed-modulated stereo spray).
    if (D.WetSprayGainL > 0.0008f || D.WetSprayGainR > 0.0008f)
    {
        const float HpCoef = 1.f - FMath::Exp(-2.f * UE_PI * 1900.f * Dt);
        const float LpCoef = 1.f - FMath::Exp(-2.f * UE_PI * 7200.f * Dt);
        const float GL = D.WetSprayGainL * 0.26f;
        const float GR = D.WetSprayGainR * 0.26f;
        for (int32 I = 0; I < Count; ++I)
        {
            const float NL = Rng.NextSigned();
            const float NR = Rng.NextSigned();
            D.WetHpLpL += HpCoef * (NL - D.WetHpLpL);
            D.WetBandLpL += LpCoef * ((NL - D.WetHpLpL) - D.WetBandLpL);
            D.WetHpLpR += HpCoef * (NR - D.WetHpLpR);
            D.WetBandLpR += LpCoef * ((NR - D.WetHpLpR) - D.WetBandLpR);
            const float OutL = D.WetBandLpL * GL;
            const float OutR = D.WetBandLpR * GR;
            TireBus.BufL[I] += OutL * PanMain + OutR * PanCross;
            TireBus.BufR[I] += OutR * PanMain + OutL * PanCross;
        }
    }

    // =========================================================================
    // BRAKES & ASSISTS BUS (Multi-Layer GT3 / SU7 Carbon-Ceramic + Bosch M5 ABS)
    // =========================================================================

    // Layer 1 & 3: Friction Pad Bite + Heavy Caliper Groan + Speed-Locked Slotted-Disc Whir (300-900 Hz)
    const bool bRunBite = (D.BrakeBiteGainL > 0.0008f || D.BrakeBiteGainR > 0.0008f);
    const bool bRunWhir = (D.BrakeWhirGainL > 0.0008f || D.BrakeWhirGainR > 0.0008f);
    if (bRunBite || bRunWhir)
    {
        const double BrkStep = double(FMath::Clamp(0.78f + 0.46f * SpeedNorm, 0.72f, 1.38f)) * double(RateScale);
        const float BiteGL = D.BrakeBiteGainL * 0.42f;
        const float BiteGR = D.BrakeBiteGainR * 0.42f;
        const float GroanGL = D.BrakeGroanGainL * 0.24f;
        const float GroanGR = D.BrakeGroanGainR * 0.24f;
        const float GroanLpCoef = 1.f - FMath::Exp(-2.f * UE_PI * 360.f * Dt);

        // Ventilated/slotted disc passing frequency: 28 effective slots/rev on 0.35 m wheel radius:
        //   250 km/h (69.44 m/s) -> 31.58 rev/s -> 884 Hz
        //    80 km/h (22.22 m/s) -> 10.11 rev/s -> 283 Hz  (exact 3.125:1 sweep!)
        const float WheelRevHz = SpeedMps / (2.f * UE_PI * 0.35f);
        const float SlotHz = FMath::Clamp(28.0f * WheelRevHz, 70.f, 1250.f);
        const float WhirStepL = SlotHz * Dt;
        const float WhirStepR = (SlotHz * 1.014f) * Dt;
        const float WhirGL = D.BrakeWhirGainL * 0.20f;
        const float WhirGR = D.BrakeWhirGainR * 0.20f;

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f, Tmp = 0.f;
            if (BiteGL > 0.0005f || GroanGL > 0.0005f)
            {
                float BL = 0.f;
                SampleLoopCubic(Bank->TrackBrakeBite, D.BrakeBitePosL, BrkStep, BL, Tmp);
                D.DiscGroanLpL += GroanLpCoef * (BL - D.DiscGroanLpL);
                SideL += BL * BiteGL + D.DiscGroanLpL * GroanGL;
            }
            if (BiteGR > 0.0005f || GroanGR > 0.0005f)
            {
                float BR = 0.f;
                SampleLoopCubic(Bank->TrackBrakeBite, D.BrakeBitePosR, BrkStep * 1.011, Tmp, BR);
                D.DiscGroanLpR += GroanLpCoef * (BR - D.DiscGroanLpR);
                SideR += BR * BiteGR + D.DiscGroanLpR * GroanGR;
            }

            if (WhirGL > 0.0005f)
            {
                D.DiscWhirPhaseL += WhirStepL;
                if (D.DiscWhirPhaseL >= 1.f) D.DiscWhirPhaseL -= 1.f;
                const float P = 2.f * UE_PI * D.DiscWhirPhaseL;
                const float Mod = 0.68f + 0.32f * FMath::Sin(P);
                const float WhirL = 0.66f * FMath::Sin(P) + 0.26f * FMath::Sin(2.f * P + 0.4f) + 0.14f * Rng.NextSigned() * Mod;
                SideL += WhirL * WhirGL;
            }
            if (WhirGR > 0.0005f)
            {
                D.DiscWhirPhaseR += WhirStepR;
                if (D.DiscWhirPhaseR >= 1.f) D.DiscWhirPhaseR -= 1.f;
                const float P = 2.f * UE_PI * D.DiscWhirPhaseR;
                const float Mod = 0.68f + 0.32f * FMath::Sin(P);
                const float WhirR = 0.66f * FMath::Sin(P) + 0.26f * FMath::Sin(2.f * P + 0.9f) + 0.14f * Rng.NextSigned() * Mod;
                SideR += WhirR * WhirGR;
            }

            BrakeBus.BufL[I] += SideL * PanMain + SideR * PanCross;
            BrakeBus.BufR[I] += SideR * PanMain + SideL * PanCross;
        }
    }

    // Layer 2: GT3 Racing Brake Squeal (2.8-7.5 kHz metallic narrowband harmonic chirp)
    if (D.BrakeSquealGainL > 0.0008f || D.BrakeSquealGainR > 0.0008f)
    {
        const float TempL = (BrakeTempDen[0] > 1e-4f) ? (BrakeTempNum[0] / BrakeTempDen[0]) : 300.f;
        const float TempR = (BrakeTempDen[1] > 1e-4f) ? (BrakeTempNum[1] / BrakeTempDen[1]) : 300.f;
        // Slight thermal + speed pitch drift keeps squeal organic & vivid across braking zones.
        const float PitchDriftL = 1.f + FMath::Clamp((TempL - 280.f) * 0.00025f, -0.05f, 0.07f) + 0.04f * SpeedNorm;
        const float PitchDriftR = 1.f + FMath::Clamp((TempR - 280.f) * 0.00025f, -0.05f, 0.07f) + 0.04f * SpeedNorm;

        // 3 metallic race-pad eigenmodes strictly inside 2.8-7.5 kHz: ~3.45 kHz, ~5.12 kHz, ~6.65 kHz.
        const float StepL0 = FMath::Clamp(3450.f * PitchDriftL, 2850.f, 4400.f) * Dt;
        const float StepL1 = FMath::Clamp(5120.f * PitchDriftL, 4200.f, 6100.f) * Dt;
        const float StepL2 = FMath::Clamp(6650.f * PitchDriftL, 5600.f, 7450.f) * Dt;

        const float StepR0 = FMath::Clamp(3540.f * PitchDriftR, 2850.f, 4450.f) * Dt;
        const float StepR1 = FMath::Clamp(4990.f * PitchDriftR, 4200.f, 6100.f) * Dt;
        const float StepR2 = FMath::Clamp(6790.f * PitchDriftR, 5600.f, 7450.f) * Dt;

        const float ModStep = (14.f + 12.f * SpeedNorm) * Dt; // wheel-rotation asperity shimmer
        const float SqGL = D.BrakeSquealGainL * 0.145f;       // crisp, unmistakable, non-fatiguing
        const float SqGR = D.BrakeSquealGainR * 0.145f;

        for (int32 I = 0; I < Count; ++I)
        {
            D.BrkSqModPhase += ModStep;
            if (D.BrkSqModPhase >= 1.f) D.BrkSqModPhase -= 1.f;
            const float AsperityL = 0.64f + 0.36f * FMath::Sin(2.f * UE_PI * D.BrkSqModPhase);
            const float AsperityR = 0.64f + 0.36f * FMath::Sin(2.f * UE_PI * D.BrkSqModPhase + 1.1f);

            float OutL = 0.f, OutR = 0.f;
            if (SqGL > 0.0003f)
            {
                D.BrkSqPhaseL[0] += StepL0; if (D.BrkSqPhaseL[0] >= 1.f) D.BrkSqPhaseL[0] -= 1.f;
                D.BrkSqPhaseL[1] += StepL1; if (D.BrkSqPhaseL[1] >= 1.f) D.BrkSqPhaseL[1] -= 1.f;
                D.BrkSqPhaseL[2] += StepL2; if (D.BrkSqPhaseL[2] >= 1.f) D.BrkSqPhaseL[2] -= 1.f;
                const float S = 0.62f * FMath::Sin(2.f * UE_PI * D.BrkSqPhaseL[0])
                              + 0.36f * FMath::Sin(2.f * UE_PI * D.BrkSqPhaseL[1])
                              + 0.22f * FMath::Sin(2.f * UE_PI * D.BrkSqPhaseL[2]);
                OutL = S * AsperityL * SqGL;
            }
            if (SqGR > 0.0003f)
            {
                D.BrkSqPhaseR[0] += StepR0; if (D.BrkSqPhaseR[0] >= 1.f) D.BrkSqPhaseR[0] -= 1.f;
                D.BrkSqPhaseR[1] += StepR1; if (D.BrkSqPhaseR[1] >= 1.f) D.BrkSqPhaseR[1] -= 1.f;
                D.BrkSqPhaseR[2] += StepR2; if (D.BrkSqPhaseR[2] >= 1.f) D.BrkSqPhaseR[2] -= 1.f;
                const float S = 0.62f * FMath::Sin(2.f * UE_PI * D.BrkSqPhaseR[0])
                              + 0.36f * FMath::Sin(2.f * UE_PI * D.BrkSqPhaseR[1])
                              + 0.22f * FMath::Sin(2.f * UE_PI * D.BrkSqPhaseR[2]);
                OutR = S * AsperityR * SqGR;
            }
            BrakeBus.BufL[I] += OutL * PanMain + OutR * PanCross;
            BrakeBus.BufR[I] += OutR * PanMain + OutL * PanCross;
        }
    }

    // Layer 4: Audible Bosch M5 ABS Hydraulic Solenoid Chatter (8-16 Hz rhythmic pulse/thump)
    if (bAbsSideActive[0] || bAbsSideActive[1] || D.AbsPulseEnvL > 0.001f || D.AbsPulseEnvR > 0.001f)
    {
        const float AbsHzL = 8.f + 8.f * AbsSideDuty[0];
        const float AbsHzR = 8.f + 8.f * AbsSideDuty[1];
        const float CycleStepL = AbsHzL * Dt;
        const float CycleStepR = AbsHzR * Dt;
        const float ThumpStepL = (126.f + 22.f * AbsSideDuty[0]) * Dt;
        const float ThumpStepR = (128.f + 22.f * AbsSideDuty[1]) * Dt;
        const float ClickStepL = 1920.f * Dt;
        const float ClickStepR = 2040.f * Dt;
        const float PulseDecay = FMath::Exp(-Dt / 0.022f); // 22 ms crisp hydraulic pump thump
        const float ClickDecay = FMath::Exp(-Dt / 0.0055f); // 5.5 ms solenoid valve click

        // Keep L/R hydraulic pump phase coherent (tiny 0.02-cycle stereo spread) when both sides
        // run symmetric ABS so mono & stereo both deliver punchy 8-16 Hz Bosch M5 cadence!
        if (bAbsSideActive[0] && bAbsSideActive[1] && FMath::Abs(AbsHzL - AbsHzR) < 0.25f)
        {
            const float TargetR = FMath::Fmod(D.AbsCyclePhaseL + 0.02f, 1.f);
            float Diff = TargetR - D.AbsCyclePhaseR;
            if (Diff > 0.5f) Diff -= 1.f;
            else if (Diff < -0.5f) Diff += 1.f;
            D.AbsCyclePhaseR = FMath::Fmod(D.AbsCyclePhaseR + Diff * 0.45f + 1.f, 1.f);
        }

        // Fire immediately on physics ValveState Dump/Apply transition if envelope is ready.
        if (bAbsValveEdge[0] && D.AbsPulseEnvL < 0.35f)
        {
            D.AbsPulseEnvL = 0.78f + 0.22f * AbsSideDuty[0];
            D.AbsClickEnvL = D.AbsPulseEnvL;
            D.AbsCyclePhaseL = 0.f;
            D.AbsThumpPhaseL = 0.f;
            D.AbsClickPhaseL = 0.f;
        }
        if (bAbsValveEdge[1] && D.AbsPulseEnvR < 0.35f)
        {
            D.AbsPulseEnvR = 0.78f + 0.22f * AbsSideDuty[1];
            D.AbsClickEnvR = D.AbsPulseEnvR;
            D.AbsCyclePhaseR = 0.02f;
            D.AbsThumpPhaseR = 0.f;
            D.AbsClickPhaseR = 0.f;
        }

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f;
            if (bAbsSideActive[0])
            {
                D.AbsCyclePhaseL += CycleStepL;
                if (D.AbsCyclePhaseL >= 1.f)
                {
                    D.AbsCyclePhaseL -= 1.f;
                    const float Amp = 0.72f + 0.28f * AbsSideDuty[0];
                    D.AbsPulseEnvL = Amp;
                    D.AbsClickEnvL = Amp;
                    D.AbsThumpPhaseL = 0.f;
                    D.AbsClickPhaseL = 0.f;
                }
            }
            if (bAbsSideActive[1])
            {
                D.AbsCyclePhaseR += CycleStepR;
                if (D.AbsCyclePhaseR >= 1.f)
                {
                    D.AbsCyclePhaseR -= 1.f;
                    const float Amp = 0.72f + 0.28f * AbsSideDuty[1];
                    D.AbsPulseEnvR = Amp;
                    D.AbsClickEnvR = Amp;
                    D.AbsThumpPhaseR = 0.f;
                    D.AbsClickPhaseR = 0.f;
                }
            }

            // Realistic hydraulic pressure modulation: Bosch M5 dump/re-apply cycles caliper pressure
            // sharply between dump valley (~24%) and apply peak (100%) alongside the solenoid thump!
            const float PressureModL = bAbsSideActive[0] ? (0.24f + 0.76f * D.AbsPulseEnvL) : 1.f;
            const float PressureModR = bAbsSideActive[1] ? (0.24f + 0.76f * D.AbsPulseEnvR) : 1.f;
            BrakeBus.BufL[I] *= PressureModL;
            BrakeBus.BufR[I] *= PressureModR;

            if (D.AbsPulseEnvL > 0.0005f)
            {
                D.AbsThumpPhaseL += ThumpStepL; if (D.AbsThumpPhaseL >= 1.f) D.AbsThumpPhaseL -= 1.f;
                D.AbsClickPhaseL += ClickStepL; if (D.AbsClickPhaseL >= 1.f) D.AbsClickPhaseL -= 1.f;
                const float TP = 2.f * UE_PI * D.AbsThumpPhaseL;
                const float Thump = (0.76f * FMath::Sin(TP) + 0.28f * FMath::Sin(2.f * TP)) * D.AbsPulseEnvL * 0.56f;
                const float Click = (0.70f * FMath::Sin(2.f * UE_PI * D.AbsClickPhaseL) + 0.30f * Rng.NextSigned()) * D.AbsClickEnvL * 0.26f;
                SideL = Thump + Click;
                D.AbsPulseEnvL *= PulseDecay;
                D.AbsClickEnvL *= ClickDecay;
            }
            if (D.AbsPulseEnvR > 0.0005f)
            {
                D.AbsThumpPhaseR += ThumpStepR; if (D.AbsThumpPhaseR >= 1.f) D.AbsThumpPhaseR -= 1.f;
                D.AbsClickPhaseR += ClickStepR; if (D.AbsClickPhaseR >= 1.f) D.AbsClickPhaseR -= 1.f;
                const float TP = 2.f * UE_PI * D.AbsThumpPhaseR;
                const float Thump = (0.76f * FMath::Sin(TP) + 0.28f * FMath::Sin(2.f * TP)) * D.AbsPulseEnvR * 0.56f;
                const float Click = (0.70f * FMath::Sin(2.f * UE_PI * D.AbsClickPhaseR) + 0.30f * Rng.NextSigned()) * D.AbsClickEnvR * 0.26f;
                SideR = Thump + Click;
                D.AbsPulseEnvR *= PulseDecay;
                D.AbsClickEnvR *= ClickDecay;
            }
            BrakeBus.BufL[I] += SideL * PanMain + SideR * PanCross;
            BrakeBus.BufR[I] += SideR * PanMain + SideL * PanCross;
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
