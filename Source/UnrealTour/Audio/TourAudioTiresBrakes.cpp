#include "TourSound.h"
#include "TourAudioTireProfile.h"
#include "TourAudioChassisProfile.h"

namespace TourAudio
{
static FORCEINLINE float SafeFinite(float V, float Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

static FORCEINLINE float ComputeScrubLpCoef(float SampleRate, float Brightness)
{
    const float CutoffHz = FMath::Lerp(TireAcoustics::ScrubLpMinHz, TireAcoustics::ScrubLpMaxHz,
        FMath::Clamp(Brightness, 0.f, 1.f));
    return ComputeOnePoleLpCoef(SampleRate, CutoffHz);
}

static FORCEINLINE float ComputeBurnoutLpCoef(float SampleRate, float Intensity)
{
    const float CutoffHz = FMath::Lerp(TireAcoustics::BurnoutLpMinHz, TireAcoustics::BurnoutLpMaxHz,
        FMath::Clamp(Intensity, 0.f, 1.f));
    return ComputeOnePoleLpCoef(SampleRate, CutoffHz);
}
}

namespace TourSound
{
using namespace TourAudio;

void FVoice::RenderTiresAndBrakesLegacySubBlock(int32 Count)
{
    namespace TA = TourAudio::TireAcoustics;
    const FRoad& Road = State.Road;
    const float Speed = FMath::Clamp(State.SpeedKph / TA::RefMaxSpeedKph, 0.f, 1.2f);
    const float Moving = Unit(State.SpeedKph * TA::MovingGateKphScale);
    if (Moving <= 0.001f) return;

    const float Roll = Moving * (0.22f + 0.78f * FMath::Sqrt(FMath::Max(Speed, 0.f)));
    const float Hard = FMath::Max(Road.Contact - Road.Turf, 0.f);
    const float RateScale = TA::NominalSampleRateHz / Rate;

    FAudioBusStrip& TireBus = Mixer.Bus(EAudioBus::TiresAndSurface);
    FAudioBusStrip& BrakeBus = Mixer.Bus(EAudioBus::BrakesAndAssists);

    // 1) Asphalt tire-tread rolling bed -> TiresAndSurface.
    if (Hard > 0.001f)
    {
        const double RollStep = double(FMath::Clamp(TA::RollStepBase + TA::RollStepSpeedSlope * Speed, TA::RollStepMin, TA::RollStepMax)) * double(RateScale);
        const float G = Roll * Hard * TA::RollBedGain;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackTireRoll, TireRollPos, RollStep, L, R);
            TireBus.BufL[I] += L * G;
            TireBus.BufR[I] += R * G;
        }
    }

    // 2) Progressive tire scrub & slip-angle shear -> TiresAndSurface.
    if (Road.Scrub > 0.002f)
    {
        const float ScrubAmt = FMath::SmoothStep(0.02f, 0.55f, Road.Scrub);
        const float SquealAmt = FMath::SmoothStep(0.28f, 0.95f, Road.Scrub);
        const double ScStep = double(FMath::Clamp(0.85f + 0.35f * Speed + 0.18f * Road.Scrub, 0.80f, 1.45f)) * double(RateScale);
        const double SqStep = double(FMath::Clamp(0.88f + 0.26f * Speed + 0.22f * Road.Scrub, 0.82f, 1.48f)) * double(RateScale);
        const float ScGain = Moving * ScrubAmt * 0.45f;
        const float SqGain = Moving * SquealAmt * 0.56f;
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

    // 3) Serrated kerb rumble / thump -> TiresAndSurface.
    if (Road.Kerb > 0.001f)
    {
        const double KerbStep = double(FMath::Clamp(State.SpeedKph / 54.f, TA::KerbStepMin, 3.2f)) * double(RateScale);
        const float G = Moving * Road.Kerb * (0.75f + 0.45f * Speed) * TA::KerbRibGain;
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
        const float G = TurfSpeed * (0.38f + 0.62f * FMath::Sqrt(FMath::Max(Speed, 0.f))) * Road.Turf * SlipMod * TA::GrassBedGain;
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
        const float G = LooseSpeed * (0.40f + 0.60f * FMath::Sqrt(FMath::Max(Speed, 0.f))) * Road.Loose * TA::GravelBedGain;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackGravelLoose, GravelPos, GrStep, L, R);
            TireBus.BufL[I] += L * G;
            TireBus.BufR[I] += R * G;
        }
    }

    // 6) Cast-iron / carbon race brake bite & pad friction -> dedicated BrakesAndAssists bus.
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

    namespace TA = TourAudio::TireAcoustics;
    namespace BA = TourAudio::BrakeAcoustics;

    const FWheelTelemetry& W = State.Wheel;
    FTiresBrakesDsp& D = TiresBrakes;

    if (!D.bFiltersInit)
    {
        D.AbsTickBpL.Tune(Rate, BA::AbsTickBpHzL, BA::AbsTickBpQ);
        D.AbsTickBpR.Tune(Rate, BA::AbsTickBpHzR, BA::AbsTickBpQ);
        D.AbsLinkBpL.Tune(Rate, BA::AbsLinkBpHzL, BA::AbsLinkBpQ);
        D.AbsLinkBpR.Tune(Rate, BA::AbsLinkBpHzR, BA::AbsLinkBpQ);
        D.BurnoutBodyBpL.Tune(Rate, TA::BurnoutBodyBaseHzL + 50.f, TA::BurnoutBodyQ);
        D.BurnoutBodyBpR.Tune(Rate, TA::BurnoutBodyBaseHzR + 62.f, TA::BurnoutBodyQ);
        D.BurnoutChirpBpL.Tune(Rate, TA::BurnoutChirpBaseHzL + 140.f, TA::BurnoutChirpQ);
        D.BurnoutChirpBpR.Tune(Rate, TA::BurnoutChirpBaseHzR + 160.f, TA::BurnoutChirpQ);
        D.LockShudderBpL.Tune(Rate, TA::LockShudderBaseHz + 50.f, TA::LockShudderQ);
        D.LockShudderBpR.Tune(Rate, TA::LockShudderBaseHz + 70.f, TA::LockShudderQ);
        D.PuddleWhooshBpL.Tune(Rate, TA::PuddleWhooshHzL, 0.95f);
        D.PuddleWhooshBpR.Tune(Rate, TA::PuddleWhooshHzR, 0.95f);
        D.PuddleSplashBpL.Tune(Rate, TA::PuddleSplashHzL, 0.85f);
        D.PuddleSplashBpR.Tune(Rate, TA::PuddleSplashHzR, 0.85f);
        D.WetGrooveBpL.Tune(Rate, 380.f, TA::WetGrooveQ);
        D.WetGrooveBpR.Tune(Rate, 398.f, TA::WetGrooveQ);
        D.AquaplaneWashBpL.Tune(Rate, TA::AquaplaneWashHzL, TA::AquaplaneWashQ);
        D.AquaplaneWashBpR.Tune(Rate, TA::AquaplaneWashHzR, TA::AquaplaneWashQ);

        // Decoupled fixed-frequency kerb chassis thud resonators (speed-independent Front 86 Hz / Rear 68 Hz).
        for (int32 S = 0; S < 2; ++S)
        {
            const float SideDetune = (S == 0) ? 1.0f : 1.035f;
            D.AxleKerbChassisBp[0][S].Tune(Rate, TA::KerbFrontChassisHz * SideDetune, TA::KerbChassisQ);
            D.AxleKerbChassisBp[1][S].Tune(Rate, TA::KerbRearChassisHz * SideDetune, TA::KerbChassisQ);
            D.AxleCarcassBp[0][S].Tune(Rate, 230.f * SideDetune, TA::CarcassFrontQ);
            D.AxleCarcassBp[1][S].Tune(Rate, 155.f * SideDetune, TA::CarcassRearQ);
            D.AxleChatterBp0[0][S].Tune(Rate, 780.f * SideDetune, TA::ChatterFrontQ0);
            D.AxleChatterBp1[0][S].Tune(Rate, 1260.f * SideDetune, TA::ChatterFrontQ1);
            D.AxleChatterBp0[1][S].Tune(Rate, 465.f * SideDetune, TA::ChatterRearQ0);
            D.AxleChatterBp1[1][S].Tune(Rate, 815.f * SideDetune, TA::ChatterRearQ1);
        }

        // Audio 1.2 Pillar 2: Cellasto packer modal resonators (Front 76 Hz / Rear 58 Hz),
        // high-speed damper bypass valve hiss, and low-speed caliper stick-slip groan resonators.
        namespace SA = SuspensionAcoustics;
        D.PackerBodyBp[0].Tune(Rate, SA::FrontPackerBodyHz, SA::FrontPackerBodyQ);
        D.PackerHarmBp[0].Tune(Rate, SA::FrontPackerHarmHz, SA::FrontPackerHarmQ);
        D.PackerBodyBp[1].Tune(Rate, SA::RearPackerBodyHz,  SA::RearPackerBodyQ);
        D.PackerHarmBp[1].Tune(Rate, SA::RearPackerHarmHz,  SA::RearPackerHarmQ);
        D.DamperValveBpL.Tune(Rate, SA::DamperValveHzL, SA::DamperValveQ);
        D.DamperValveBpR.Tune(Rate, SA::DamperValveHzR, SA::DamperValveQ);
        const FBrakeMaterialAcousticProfile InitBrk = GetBrakeMaterialProfile(0u, EVehicleProfile::GT3_V10);
        D.BrakeLowGroanBp0L.Tune(Rate, InitBrk.LowGroanHz0L, InitBrk.LowGroanQ);
        D.BrakeLowGroanBp1L.Tune(Rate, InitBrk.LowGroanHz1L, InitBrk.LowGroanQ);
        D.BrakeLowGroanBp0R.Tune(Rate, InitBrk.LowGroanHz0R, InitBrk.LowGroanQ);
        D.BrakeLowGroanBp1R.Tune(Rate, InitBrk.LowGroanHz1R, InitBrk.LowGroanQ);
        D.bFiltersInit = true;
    }

    const float SubDt = Dt * float(Count);
    const float SubKerbAtk  = ComputeRateEnvCoef(SubDt, TA::KerbAttackRateHz);
    const float SubKerbRel  = ComputeRateEnvCoef(SubDt, TA::KerbReleaseRateHz);
    const float SubTireAtk  = ComputeRateEnvCoef(SubDt, TA::TireAttackRateHz);
    const float SubTireRel  = ComputeRateEnvCoef(SubDt, TA::TireReleaseRateHz);
    const float SubBrakeAtk = ComputeRateEnvCoef(SubDt, TA::BrakeAttackRateHz);
    const float SubBrakeRel = ComputeRateEnvCoef(SubDt, TA::BrakeReleaseRateHz);
    const float SubMed      = ComputeRateEnvCoef(SubDt, TA::MediumSmoothRateHz);

    const float SpeedKph = FMath::Clamp(SafeFinite(State.SpeedKph, 0.f), 0.f, TA::MaxClampedSpeedKph);
    const float SpeedMps = SpeedKph * TA::KphToMps;
    const float SpeedNorm = FMath::Clamp(SpeedKph / TA::RefMaxSpeedKph, 0.f, 1.2f);
    const float Moving = Unit(SpeedKph * TA::MovingGateKphScale);
    const float MovingBrake = FMath::SmoothStep(BA::MinSpeedKph, BA::FullSpeedKph, SpeedKph);
    const float RateScale = TA::NominalSampleRateHz / Rate;
    const bool bGT3 = IsGt3IceProfile(State.Profile);

    // Data-driven compound profile (0=Pirelli DHE Slick, 1=SU7 Road Sport, 2=Pirelli WHB Wet).
    const uint8 Compound = (W.CompoundKind <= 2u) ? W.CompoundKind : (bGT3 ? 0u : 1u);
    const FTireCompoundAcousticProfile Prof = GetTireCompoundAcousticProfile(Compound);

    // Dual-Axle (A=0 Front, A=1 Rear) x Side (S=0 Left, S=1 Right) physical targets.
    float TargetAxleCarcass[2][2] = {};
    float TargetAxleChatter[2][2] = {};
    float TargetAxleShear[2][2] = {};
    float TargetAxleKerb[2][2] = {};
    float AxlePitch[2][2] = {{Prof.PitchMul, Prof.PitchMul}, {Prof.PitchMul, Prof.PitchMul}};
    float AxleBright[2][2] = {{0.45f, 0.45f}, {0.35f, 0.35f}};
    float AxleCold[2][2] = {};
    float AxleCooked[2][2] = {};
    float AxleGrain[2][2] = {};
    float AxleVSlipNorm[2][2] = {{SpeedNorm, SpeedNorm}, {SpeedNorm, SpeedNorm}};
    float AxleKerbRelief[2][2] = {{1.f, 1.f}, {1.f, 1.f}};
    bool bAxleChirpTrigger[2][2] = {};

    // Per-side (0=Left, 1=Right) shared surface, burnout, lockup, wet & brake targets.
    float TargetRoll[2] = {0.f, 0.f};
    float TargetBurnout[2] = {0.f, 0.f};
    float TargetLockup[2] = {0.f, 0.f};
    float TargetLockShudder[2] = {0.f, 0.f};
    float TargetGrass[2] = {0.f, 0.f};
    float TargetGravel[2] = {0.f, 0.f};
    float TargetWetSpray[2] = {0.f, 0.f};
    float TargetWetGroove[2] = {0.f, 0.f};
    float TargetAquaWash[2] = {0.f, 0.f};
    float TargetMarbles[2] = {0.f, 0.f};
    float SideMaxPuddleDepthMm[2] = {0.f, 0.f};
    float SideMaxAquaplane[2] = {0.f, 0.f};
    float SideHardLoad[2] = {0.f, 0.f};

    float LockFreqNum[2] = {0.f, 0.f}, LockFreqDen[2] = {0.f, 0.f};
    float BurnoutTreadNum[2] = {0.f, 0.f}, BurnoutTreadDen[2] = {0.f, 0.f};
    float BurnoutTempNum[2] = {0.f, 0.f}, BurnoutTempDen[2] = {0.f, 0.f};
    float BurnoutVSlipNum[2] = {0.f, 0.f}, BurnoutVSlipDen[2] = {0.f, 0.f};
    float BurnoutPowerNum[2] = {0.f, 0.f}, BurnoutPowerDen[2] = {0.f, 0.f};
    float GravelSpeedNormSide[2] = {SpeedNorm, SpeedNorm};
    float GrassSpeedNormSide[2]  = {SpeedNorm, SpeedNorm};

    float TargetBrakeBite[2] = {0.f, 0.f};
    float TargetBrakeGroan[2] = {0.f, 0.f};
    float TargetBrakeLowGroan[2] = {0.f, 0.f};
    float TargetBrakeSqueal[2] = {0.f, 0.f};
    float TargetBrakeWhir[2] = {0.f, 0.f};
    float BrakeTempNum[2] = {0.f, 0.f}, BrakeTempDen[2] = {0.f, 0.f};
    float WhirWheelRevHzNum[2] = {0.f, 0.f}, WhirWheelRevHzDen[2] = {0.f, 0.f};

    // Audio 1.2 Pillar 2: Brake disc material profile (Cast-Iron GT3 vs Carbon-Ceramic SU7)
    // and Cellasto packer / high-speed damper valve telemetry accumulators.
    const FBrakeMaterialAcousticProfile BrkMat = GetBrakeMaterialProfile(W.BrakeDiscMaterial, State.Profile);
    float AxlePackerSustain[2] = {0.f, 0.f};
    float AxlePackerPanNum[2] = {0.f, 0.f};
    float AxlePackerPanDen[2] = {0.f, 0.f};
    float SideDamperVel[2] = {0.f, 0.f};

    bool bAbsSideActive[2] = {false, false};
    float AbsSideDuty[2] = {0.f, 0.f};
    bool bAbsValveEdge[2] = {false, false};

    const float GlobalWet = Unit(SafeFinite(W.Wetness, 0.f));
    const bool bAuthoritativeWet = (State.bPerWheelWetnessAuthoritative != 0u);
    const float SpeedSqRaw = SpeedNorm * SpeedNorm;
    const float WetSpeedSqCurve = SpeedSqRaw / (1.f + 0.55f * SpeedSqRaw);
    const float MaxBrkFrontNm = (W.MaxBrakeTorqueNm[0] > 200.f) ? W.MaxBrakeTorqueNm[0] : (bGT3 ? 3800.f : 4500.f);
    const float MaxBrkRearNm  = (W.MaxBrakeTorqueNm[1] > 200.f) ? W.MaxBrakeTorqueNm[1] : (bGT3 ? 2100.f : 2400.f);

    for (int32 I = 0; I < NumWheels; ++I)
    {
        const int32 Side = (I & 1);   // 0=Left (FL,RL), 1=Right (FR,RR)
        const int32 Axle = (I >> 1);  // 0=Front (FL,FR), 1=Rear (RL,RR)
        const bool bFront = (Axle == 0);

        const float NomLoadN = (W.NominalLoadN[I] > 100.f) ? W.NominalLoadN[I] : (bGT3 ? 3500.f : 6000.f);
        const float LoadN = FMath::Max(SafeFinite(W.LoadN[I], 0.f), 0.f);
        const float LoadRatio = FMath::Clamp(LoadN / NomLoadN, 0.f, 2.5f);
        const float LoadW = (LoadRatio > 0.002f) ? (0.5f * FMath::Sqrt(LoadRatio)) : 0.f;
        const float CarcassLoadW = (LoadRatio > 0.002f) ? (0.5f * FMath::Pow(LoadRatio, TA::LoadPowerExponent)) : 0.f;

        const float RCorner = FMath::Clamp(SafeFinite(W.WheelRadiusM[I], TA::DefaultWheelRadiusM), TA::MinWheelRadiusM, TA::MaxWheelRadiusM);
        const float RawRoadSpd = SafeFinite(W.RoadSpeedMps[I], 0.f);
        const float WheelRoadSpeedMps = (FMath::Abs(RawRoadSpd) > 1e-4f) ? FMath::Abs(RawRoadSpd) : SpeedMps;
        const float WheelOmegaAbs = FMath::Abs(SafeFinite(W.WheelOmegaRad[I], 0.f));
        const float VSlipLon = SafeFinite(W.VSlipLonMps[I], 0.f);
        const float VSlipLat = SafeFinite(W.VSlipLatMps[I], 0.f);
        const float BurnoutIn = Unit(SafeFinite(W.BurnoutIntensity[I], 0.f));
        const float DriftIn   = Unit(SafeFinite(W.DriftIntensity[I], 0.f));
        const float LockupIn  = Unit(SafeFinite(W.LockupIntensity[I], 0.f));
        const float GravelDustIn = Unit(SafeFinite(W.GravelDustIntensity[I], 0.f));
        const float SlipPowerW = FMath::Max(SafeFinite(W.SlipPowerW[I], 0.f), 0.f);

        float VSlipTotal = FMath::Max(SafeFinite(W.VSlipTotalMps[I], 0.f), FMath::Sqrt(VSlipLon * VSlipLon + VSlipLat * VSlipLat));
        // Standstill locked wheels (RoadSpeedMps < 1.5 m/s, zero wheelspin) are motionless on tarmac -> strictly 0 slip!
        const bool bStandstillLocked = (WheelRoadSpeedMps < TA::LockupMinRoadSpeedMps)
            && ((W.bWheelLocked[I] != 0u) || (LockupIn > 0.01f))
            && (BurnoutIn <= 0.01f) && (VSlipLon <= 0.5f) && (FMath::Abs(VSlipLat) <= 0.5f);
        if (bStandstillLocked)
        {
            VSlipTotal = 0.f;
        }
        else if (VSlipTotal < 1e-4f)
        {
            const float MaxInt = FMath::Max3(BurnoutIn, DriftIn, (WheelRoadSpeedMps >= TA::LockupMinRoadSpeedMps) ? LockupIn : 0.f);
            if (MaxInt > 0.01f)
                VSlipTotal = 3.5f + 12.f * MaxInt;
        }
        const float WheelTreadSpeedMps = (WheelOmegaAbs > 1e-4f)
            ? (WheelOmegaAbs * RCorner)
            : FMath::Max(0.f, WheelRoadSpeedMps + VSlipLon);
        const float EffGravelMotionMps = FMath::Max(WheelRoadSpeedMps, FMath::Max(WheelTreadSpeedMps, VSlipTotal));

        const float EffectiveMotionGate = bStandstillLocked ? 0.f : FMath::Max3(
            Moving,
            Unit(VSlipTotal * TA::SlipMotionVelScale),
            FMath::Max(GravelDustIn, FMath::SmoothStep(TA::GravelMinSpeedMps, TA::GravelFullSpeedMps, EffGravelMotionMps) * ((W.SurfaceKind[I] == 3 || W.SurfaceKind[I] == 4) ? 1.f : 0.f)));

        // Brake ABS valve edge detection happens before tire chatter so ABS valve pulses can inject Layer 2 micro-chirps.
        const float FricTq = FMath::Max(SafeFinite(W.BrakeFrictionTorqueNm[I], 0.f), 0.f);
        const float WheelAbsDuty = Unit(SafeFinite(W.BrakeAbsDuty[I], 0.f));
        const uint8 ValveNow = (W.BrakeAbsValveState[I] <= 2u) ? W.BrakeAbsValveState[I] : 0u;
        const bool bWheelAbsOn = (W.bBrakeAbsActive && (ValveNow != 0u || FricTq > 1.f))
            || (WheelAbsDuty > 0.08f && FricTq > 1.f && W.BrakePedal > 0.01f);
        bool bThisWheelAbsEdge = false;
        if (bWheelAbsOn && SpeedKph > BA::AbsMinSpeedKph)
        {
            bAbsSideActive[Side] = true;
            AbsSideDuty[Side] = FMath::Max(AbsSideDuty[Side], WheelAbsDuty);
            if ((ValveNow == 2u && D.PrevValveState[I] != 2u) || (ValveNow == 0u && D.PrevValveState[I] == 2u))
            {
                bAbsValveEdge[Side] = true;
                bThisWheelAbsEdge = true;
            }
        }
        D.PrevValveState[I] = ValveNow;

        if (LoadW > 0.f && EffectiveMotionGate > 0.001f)
        {
            const int8 Surf = W.SurfaceKind[I];
            float KerbW = Unit(SafeFinite(W.KerbFraction[I], 0.f));
            if (Surf == 2) KerbW = FMath::Max(KerbW, 0.85f);
            const float HeightM = FMath::Clamp(SafeFinite(W.HeightRangeM[I], 0.f), 0.f, 0.08f);
            const float KerbRelief = 1.f + TA::KerbHeightReliefScale * FMath::Min(HeightM, TA::KerbHeightMaxM);
            const bool bKerbImpactEdge = (KerbW > 0.25f && D.PrevWheelKerb[I] <= 0.15f);
            D.PrevWheelKerb[I] = KerbW;

            float GravelW = Unit(SafeFinite(W.GravelFraction[I], 0.f));
            if (Surf == 4) GravelW = FMath::Max(GravelW, Unit(1.f - KerbW));
            float GrassW = Unit(SafeFinite(W.GrassFraction[I], 0.f));
            if (Surf == 3) GrassW = FMath::Max(GrassW, Unit(1.f - KerbW - GravelW));
            if (Surf == 0 || Surf == 1 || Surf == 5 || Surf == 6)
            {
                GravelW = 0.f;
                if (GrassW < 0.01f || Surf == 5 || Surf == 6) GrassW = 0.f;
            }
            const float SoftW = Unit(GrassW + GravelW);
            const float HardW = Unit(1.f - SoftW);

            float WheelWet = Unit(SafeFinite(W.WheelWetness[I], 0.f));
            if (!bAuthoritativeWet)
            {
                WheelWet = FMath::Max(GlobalWet, WheelWet);
                if (Surf == 1) WheelWet = FMath::Max(WheelWet, 0.65f);
            }
            const float WheelDepthMm = FMath::Clamp(SafeFinite(W.WheelWaterDepthMm[I], 0.f), 0.f, 15.f);
            const float WheelAquaplane = Unit(SafeFinite(W.WheelAquaplaneRatio[I], 0.f));
            // Aquaplane dry-contact dropoff: hydroplaning lifts rubber off asphalt -> >= 6 dB drop in dry contact!
            const float ContactGround = FMath::Clamp(1.f - TA::AquaplaneDryDropFactor * WheelAquaplane, 0.12f, 1.f);

            if (HardW > 0.01f)
            {
                SideMaxPuddleDepthMm[Side] = FMath::Max(SideMaxPuddleDepthMm[Side], WheelDepthMm);
                SideMaxAquaplane[Side] = FMath::Max(SideMaxAquaplane[Side], WheelAquaplane);
                SideHardLoad[Side] += LoadW * HardW;
            }

            // 1) Physical Combined-Slip Friction Circle + Pneumatic Trail Precursor (Audio 1.0)
            const float SlipDeg = FMath::RadiansToDegrees(FMath::Abs(SafeFinite(W.SlipAngleRad[I], 0.f)));
            const float AlphaPeak = FMath::Clamp(SafeFinite(W.EffectiveAlphaPeakDeg[I], TA::DefaultAlphaPeakDeg), TA::MinAlphaPeakDeg, TA::MaxAlphaPeakDeg);
            const float AlphaNorm = SlipDeg / AlphaPeak;

            const float SignedKappa = FMath::Clamp(SafeFinite(W.SlipRatio[I], 0.f), -1.5f, 1.5f);
            const float NegSlip = FMath::Max(-SignedKappa, 0.f);
            const float PosSlip = FMath::Max(SignedKappa, 0.f);
            const float KappaNorm = FMath::Abs(SignedKappa) / FMath::Max(Prof.KappaPeakRef, 0.05f);

            const float RoadLockGate = FMath::SmoothStep(TA::LockupMinRoadSpeedMps, TA::LockupFullRoadSpeedMps, WheelRoadSpeedMps);
            const float LegacyLockAmt = (W.bWheelLocked[I] != 0u)
                ? FMath::Max(0.95f, FMath::SmoothStep(0.22f, 0.58f, NegSlip))
                : FMath::SmoothStep(0.22f, 0.62f, NegSlip);
            const float LockupAmt = FMath::Max(LockupIn, LegacyLockAmt) * RoadLockGate;

            const float BurnoutVelProxy = (VSlipLon > 2.5f && HardW > 0.f)
                ? (FMath::SmoothStep(2.5f, 14.0f, VSlipLon) * 0.85f)
                : 0.f;
            const float BurnoutAmt = FMath::Max(BurnoutIn, BurnoutVelProxy);
            const float SpinAmt = (W.bWheelSpinning[I] != 0u)
                ? FMath::Max(0.82f, FMath::SmoothStep(0.08f, 0.36f, PosSlip))
                : FMath::SmoothStep(0.08f, 0.38f, PosSlip);

            // Straight-line ABS braking (pure negative kappa, zero alpha, zero lockup) keeps a controlled
            // longitudinal carcass bite without falsely firing lateral chatter/howl above LockupM.
            const float LatPresence = FMath::SmoothStep(0.12f, 0.40f, AlphaNorm);
            const float EffKappaForRho = (SignedKappa < 0.f && LockupAmt < 0.05f)
                ? (KappaNorm * FMath::Lerp(TA::PureLongitudinalPreLimitCap, 1.0f, LatPresence))
                : KappaNorm;
            const float RhoGeom = FMath::Sqrt(AlphaNorm * AlphaNorm + EffKappaForRho * EffKappaForRho);
            const float BridgedCombined = SafeFinite(W.CombinedSlipNorm[I], -1.f);
            const float RhoEff = (BridgedCombined >= 0.f)
                ? FMath::Max(BridgedCombined * FMath::Lerp(TA::PureLongitudinalPreLimitCap, 1.0f, FMath::Max(LatPresence, FMath::Max(LockupAmt, PosSlip))), RhoGeom)
                : RhoGeom;

            const float TrailNorm = FMath::Clamp(SafeFinite(W.PneumaticTrailNorm[I], 1.f), -0.25f, 1.f);
            // FMath::SmoothStep requires A < B: invert cleanly so TrailNorm collapsing 0.68 -> 0.06 drives TrailCollapse 0 -> 1.
            const float TrailCollapse = (1.f - FMath::SmoothStep(TA::TrailCollapseLo, TA::TrailCollapseHi, TrailNorm))
                * FMath::SmoothStep(TA::TrailSlipGateLo, TA::TrailSlipGateHi, RhoEff);

            // 2) Physical 3-State Thermal, Wear & Cold-Graining Acoustic Model (using CarcassTempC, Wear, Grain!)
            const float TIn   = SafeFinite(W.TireTempInnerC[I], 85.f);
            const float TMid  = SafeFinite(W.TireTempMidC[I], 85.f);
            const float TOut  = SafeFinite(W.TireTempOuterC[I], 85.f);
            const float TFl   = SafeFinite(W.TireFlashTempC[I], 85.f);
            const float TCarc = SafeFinite(W.TireCarcassTempC[I], 85.f);
            const float Wear  = Unit(SafeFinite(W.TireWear[I], 0.f));
            const float GrainIn = Unit(SafeFinite(W.TireGrain[I], 0.f));

            const float SurfMeanC = (TIn + TMid + TOut) * (1.f / 3.f);
            const float EffTempC = 0.50f * SurfMeanC + 0.25f * TFl + 0.25f * TCarc;

            // FMath::SmoothStep requires A < B: ColdFactor = 1 at/below ColdTempC, 0 at/above OptTempC - 18 C.
            const float ColdFactor = 1.f - FMath::SmoothStep(Prof.ColdTempC, Prof.OptTempC - 18.f, 0.65f * SurfMeanC + 0.35f * TCarc);
            const float HotFactor  = FMath::SmoothStep(Prof.OptTempC + 14.f, Prof.HotTempC, EffTempC);
            const float CookedFactor = Unit(HotFactor + 0.55f * FMath::SmoothStep(0.32f, 0.88f, Wear));
            const float GrainFactor  = Unit(FMath::Max(GrainIn, 0.45f * ColdFactor * FMath::SmoothStep(0.55f, 1.0f, RhoEff)));

            const float TempPitchMul = 1.f + FMath::Clamp((Prof.OptTempC - EffTempC) * 0.0018f, -0.14f, 0.11f) - 0.06f * Wear;
            const float LoadPitchMul = 1.f - 0.045f * FMath::Clamp(LoadRatio - 1.f, -0.7f, 1.4f);
            const float AxlePitchMul = bFront ? 1.12f : 0.85f; // Clear Front crispness vs Rear wide-slick depth
            const float WetSquealDamp = (1.f - 0.42f * WheelWet) * ContactGround;
            const float WetPitchMul = 1.f + 0.06f * WheelWet;
            const float WheelPitch = Prof.PitchMul * TempPitchMul * LoadPitchMul * AxlePitchMul * WetPitchMul;

            // 3-Stage Physical Regimes driven by Friction-Circle RhoEff + Pneumatic Trail + DriftIn
            float Layer1Drive = FMath::SmoothStep(TA::Layer1OnsetRho, TA::Layer1FullRho, RhoEff);
            float Layer2Drive = FMath::SmoothStep(TA::Layer2OnsetRho, TA::Layer2FullRho, RhoEff + 0.16f * TrailCollapse);
            float Layer3Drive = FMath::SmoothStep(TA::Layer3OnsetRho, TA::Layer3FullRho, RhoEff);
            if (DriftIn > 0.001f)
            {
                const float LatVelMod = (FMath::Abs(VSlipLat) > 0.1f)
                    ? (0.65f + 0.35f * FMath::SmoothStep(1.5f, 8.5f, FMath::Abs(VSlipLat)))
                    : 1.f;
                Layer1Drive = FMath::Max(Layer1Drive, FMath::SmoothStep(0.05f, 0.35f, DriftIn) * LatVelMod);
                Layer2Drive = FMath::Max(Layer2Drive, FMath::SmoothStep(0.18f, 0.62f, DriftIn) * LatVelMod);
                Layer3Drive = FMath::Max(Layer3Drive, FMath::SmoothStep(0.45f, 0.90f, DriftIn) * LatVelMod);
            }

            // Slip dissipation power factor (graceful fallback when SlipPowerW is 0 in synthetic tests).
            const float PowerNorm = (SlipPowerW > 100.f)
                ? FMath::Pow(FMath::Clamp(SlipPowerW / TA::SlipPowerRefW, 0.08f, 1.8f), TA::SlipPowerExponent)
                : (0.62f + 0.55f * FMath::Clamp(RhoEff, 0.f, 1.3f));

            const float BrakeSlipBite = FMath::SmoothStep(0.035f, 0.110f, NegSlip) * Moving;
            const float LegacySpinScale = (BurnoutAmt > 0.05f) ? (1.f - 0.85f * BurnoutAmt) : 1.f;
            const float SpinWeight = (bFront ? 0.45f : 1.08f) * LegacySpinScale;

            // Dual-Axle Layer 1 (Carcass Scrub), Layer 2 (Pre-Limit Chatter), Layer 3 (Over-Peak Thermal Shear)
            // Once past peak slip (Layer3Drive), lateral carcass force yields past MF6.2 peak as sliding shear takes over.
            const float PostPeakCarcassYield = 1.f - 0.34f * Layer3Drive;
            const float ColdCarcassTaper = 1.f - 0.30f * ColdFactor + 0.24f * CookedFactor;
            const float CarcassAxleScale = (bFront ? 0.72f : 1.48f) * PostPeakCarcassYield * ColdCarcassTaper;
            const float ChatterThermalScale = (1.f + 0.24f * ColdFactor) * (1.f - 0.30f * CookedFactor);
            const float ChatterAxleScale = (bFront ? 1.18f : 0.80f) * ChatterThermalScale;
            const float ShearThermalScale = (1.f + 0.32f * ColdFactor) * (1.f - 0.32f * CookedFactor);
            const float ShearAxleScale   = (bFront ? 1.14f : 0.86f) * ShearThermalScale;

            const float RawCarcass = (0.76f * Layer1Drive + 0.22f * Layer2Drive + 0.48f * BrakeSlipBite
                + SpinWeight * SpinAmt + 0.45f * LockupAmt) * Prof.ScrubMul * CarcassAxleScale;
            const float RawChatter = (0.82f * Layer2Drive + 0.32f * TrailCollapse + 0.30f * Layer3Drive
                + 0.28f * GrainFactor * Layer1Drive + 0.30f * SpinWeight * SpinAmt) * (1.f + Prof.GrainChatterBoost * GrainFactor)
                * ChatterAxleScale * ContactGround;
            const float RawShear   = (0.90f * Layer3Drive + 0.24f * Layer2Drive * Layer2Drive
                + 0.92f * LockupAmt + 0.42f * LegacySpinScale * FMath::SmoothStep(0.16f, 0.50f, SpinAmt))
                * Prof.SquealMul * WetSquealDamp * ShearAxleScale;

            const float CarcassW = CarcassLoadW * HardW * EffectiveMotionGate * ContactGround * FMath::Min(RawCarcass * (0.65f + 0.45f * PowerNorm), 1.65f);
            const float ChatterW = LoadW * HardW * EffectiveMotionGate * FMath::Min(RawChatter, 1.55f);
            const float ShearW   = LoadW * HardW * EffectiveMotionGate * FMath::Min(RawShear, 1.60f);

            TargetAxleCarcass[Axle][Side] = CarcassW;
            TargetAxleChatter[Axle][Side] = ChatterW;
            TargetAxleShear[Axle][Side]   = ShearW;
            AxlePitch[Axle][Side]         = WheelPitch;
            AxleCold[Axle][Side]          = ColdFactor;
            AxleCooked[Axle][Side]        = CookedFactor;
            AxleGrain[Axle][Side]         = GrainFactor;
            AxleBright[Axle][Side]        = FMath::Clamp(
                0.24f + 0.14f * BrakeSlipBite + 0.36f * Layer2Drive + 0.30f * Layer3Drive
                + 0.32f * LockupAmt + 0.18f * ColdFactor - 0.28f * CookedFactor + (bFront ? 0.16f : -0.14f),
                0.08f, 1.f);
            AxleVSlipNorm[Axle][Side]     = FMath::Clamp(FMath::Max(WheelRoadSpeedMps, VSlipTotal) / (TA::RefMaxSpeedKph * TA::KphToMps), 0.f, 1.2f);

            // Inject Layer 2 micro-chirp on ABS valve dump/apply cycle or fresh kerb strike while loaded on asphalt!
            if ((bThisWheelAbsEdge && RhoEff > 0.38f) || (bKerbImpactEdge && Moving > 0.2f))
            {
                bAxleChirpTrigger[Axle][Side] = true;
            }

            // Rolling bed gated on Moving AND ContactGround (aquaplane lifts tire off dry asphalt!).
            const float RollMul = Moving * ContactGround * (0.22f + 0.78f * FMath::Sqrt(FMath::Max(SpeedNorm, 0.f)));
            TargetRoll[Side] += LoadW * HardW * RollMul;

            // Wave 1B Texture 1: Dedicated Longitudinal Burnout / Wheelspin Roar & Chirp (0 km/h capable!)
            if (BurnoutAmt > 0.002f && HardW > 0.001f)
            {
                const float BurnoutWeight = bFront ? 0.55f : 1.15f;
                const float BurnW = LoadW * HardW * EffectiveMotionGate * BurnoutWeight * BurnoutAmt * Prof.ScrubMul;
                TargetBurnout[Side] += BurnW;
                BurnoutTreadNum[Side] += FMath::Max(WheelTreadSpeedMps, FMath::Max(VSlipLon, 3.f)) * BurnW;
                BurnoutTreadDen[Side] += BurnW;
                BurnoutTempNum[Side]  += TFl * BurnW;
                BurnoutTempDen[Side]  += BurnW;
                BurnoutVSlipNum[Side] += FMath::Max(VSlipLon, VSlipTotal) * BurnW;
                BurnoutVSlipDen[Side] += BurnW;
                BurnoutPowerNum[Side] += SlipPowerW * BurnW;
                BurnoutPowerDen[Side] += BurnW;
            }

            // Wave 1B Texture 3: Braking Lockup Dual-Formant Howl + 160-320 Hz Flat-Spot Shudder
            const float LockupDrive = (LockupAmt + 0.24f * Layer3Drive) * Prof.SquealMul * WetSquealDamp;
            const float LockW = LoadW * HardW * EffectiveMotionGate * FMath::Min(LockupDrive, 1.45f);
            const float ShudderGate = FMath::SmoothStep(0.05f, 0.28f, LockupAmt);
            const float ShudderW = LoadW * HardW * EffectiveMotionGate * LockupAmt * ShudderGate * Prof.ScrubMul;
            TargetLockup[Side]      += LockW;
            TargetLockShudder[Side] += ShudderW;
            if (LockW > 0.001f)
            {
                const float BaseLockHz = (bFront ? TA::LockBaseHzFront : TA::LockBaseHzRear) * Prof.PitchMul * TempPitchMul * LoadPitchMul
                    * (0.92f + 0.18f * AxleVSlipNorm[Axle][Side]);
                LockFreqNum[Side] += BaseLockHz * LockW;
                LockFreqDen[Side] += LockW;
            }

            // Decoupled Kerb Target per axle (speed-locked ribs + fixed 86/68 Hz chassis thud).
            TargetAxleKerb[Axle][Side] = LoadW * KerbW * KerbRelief * Moving * (0.75f + 0.45f * SpeedNorm);
            AxleKerbRelief[Axle][Side] = KerbRelief;

            // Grass & Gravel spray gated on max(RoadSpeed, WheelTreadSpeed) for 0 km/h gravel dig-in.
            const float EffGravelNorm = FMath::Clamp(EffGravelMotionMps / (TA::RefMaxSpeedKph * TA::KphToMps), 0.f, 1.2f);
            const float TurfMotionGate = FMath::SmoothStep(TA::GrassMinSpeedMps, TA::GrassFullSpeedMps, EffGravelMotionMps);
            const float LooseMotionGate = FMath::SmoothStep(TA::GravelMinSpeedMps, TA::GravelFullSpeedMps, EffGravelMotionMps);
            const float OffSlipMod = 1.f + 0.32f * Unit(AlphaNorm * 0.5f + FMath::Abs(SignedKappa) + VSlipTotal * 0.06f);
            if (GrassW > 0.001f)
            {
                const float GrassDrive = FMath::Max(
                    TurfMotionGate * (0.38f + 0.62f * FMath::Sqrt(FMath::Max(EffGravelNorm, 0.f))) * OffSlipMod,
                    GravelDustIn * 0.85f);
                TargetGrass[Side] += LoadW * GrassW * GrassDrive;
                GrassSpeedNormSide[Side] = FMath::Max(GrassSpeedNormSide[Side], EffGravelNorm);
            }
            if (GravelW > 0.001f)
            {
                const float GravelDrive = FMath::Max(
                    LooseMotionGate * (0.40f + 0.60f * FMath::Sqrt(FMath::Max(EffGravelNorm, 0.f))) * OffSlipMod,
                    GravelDustIn * 1.15f);
                TargetGravel[Side] += LoadW * GravelW * GravelDrive;
                GravelSpeedNormSide[Side] = FMath::Max(GravelSpeedNormSide[Side], EffGravelNorm);
            }

            // Wet spray hiss (tread drainage tapers smoothly when hydroplaning on water film), WHB groove & aquaplane wash.
            if (WheelWet > 0.01f && HardW > 0.01f)
            {
                const float HydroSprayAtten = 1.f - 0.78f * WheelAquaplane;
                TargetWetSpray[Side] += LoadW * HardW * WheelWet * Moving * WetSpeedSqCurve * HydroSprayAtten;
                if (Prof.GrooveResonanceGain > 0.01f)
                {
                    TargetWetGroove[Side] += LoadW * HardW * WheelWet * Moving * ContactGround * Prof.GrooveResonanceGain * (0.45f + 0.75f * SpeedNorm);
                }
            }
            if (WheelAquaplane > 0.15f && HardW > 0.01f)
            {
                const float AquaEnv = FMath::SmoothStep(0.15f, 0.78f, WheelAquaplane);
                TargetAquaWash[Side] += LoadW * HardW * Moving * AquaEnv * (0.55f + 0.65f * SpeedNorm);
            }

            // Off-line rubber marbles pickup wheel-arch ticks (TireDebris on asphalt).
            const float Debris = Unit(SafeFinite(W.TireDebris[I], 0.f));
            if (Debris > TA::MarblesMinDebris && HardW > 0.25f && Moving > 0.05f)
            {
                TargetMarbles[Side] += LoadW * HardW * Moving * FMath::SmoothStep(TA::MarblesMinDebris, 0.85f, Debris);
            }
        }
        else
        {
            D.PrevWheelKerb[I] = 0.f;
        }

        // 3b) Audio 1.2 Pillar 2: Cellasto bump-stop/packer & high-speed damper bypass valve telemetry (0-cost bypass when idle).
        {
            namespace SA = SuspensionAcoustics;
            const float BumpN = FMath::Max(SafeFinite(W.BumpStopForceN[I], 0.f), 0.f);
            const float PrevBumpN = D.PrevBumpStopN[I];
            D.PrevBumpStopN[I] = BumpN;
            if (BumpN > SA::PackerOnsetForceN)
            {
                const float NormForce = FMath::Clamp(
                    (BumpN - SA::PackerOnsetForceN) / FMath::Max(SA::PackerFullForceN - SA::PackerOnsetForceN, 100.f),
                    0.f, 1.35f);
                AxlePackerSustain[Axle] = FMath::Max(AxlePackerSustain[Axle], NormForce);
                const float SideSign = (Side == 0) ? -0.65f : 0.65f;
                AxlePackerPanNum[Axle] += SideSign * NormForce;
                AxlePackerPanDen[Axle] += NormForce;

                const float RiseN = BumpN - PrevBumpN;
                if (RiseN > SA::PackerRiseDeltaN || (PrevBumpN <= SA::PackerOnsetForceN && BumpN > SA::PackerOnsetForceN * 1.4f))
                {
                    const float HitAmp = FMath::Clamp(
                        FMath::Sqrt(FMath::Max(NormForce, 0.05f)) * (0.65f + 0.55f * Unit(RiseN / 3500.f)),
                        0.20f, 1.25f);
                    D.PackerThudEnv[Axle] = FMath::Max(D.PackerThudEnv[Axle], HitAmp);
                }
            }
            const float AbsVcomp = FMath::Abs(SafeFinite(W.SuspVelMps[I], 0.f));
            if (AbsVcomp > SA::DamperVelOnsetMps)
            {
                const float VelNorm = FMath::SmoothStep(SA::DamperVelOnsetMps, SA::DamperVelFullMps, AbsVcomp);
                SideDamperVel[Side] = FMath::Max(SideDamperVel[Side], VelNorm);
            }
        }

        // 4) Multi-Layer GT3 & SU7 Brake Audio (strictly driven by BrakeFrictionTorqueNm == 0 on pure EV regen!)
        const bool bCornerLocked = (W.bWheelLocked[I] != 0u) || (LockupIn > 0.85f);
        if (FricTq > 1.f && MovingBrake > 0.001f)
        {
            const float MaxTq = bFront ? MaxBrkFrontNm : MaxBrkRearNm;
            const float FricLoad = FMath::Clamp(FricTq / MaxTq, 0.f, 1.4f);
            const float PresBar = FMath::Max(SafeFinite(W.BrakePressureBar[I], 0.f), 0.f);
            const float PresNorm = (PresBar > 0.5f) ? FMath::Clamp(PresBar / BA::RefLinePressureBar, 0.f, 1.25f) : FricLoad;
            const float AxleW = bFront ? BA::FrontAxleWeight : BA::RearAxleWeight;
            const float DiscTempC = FMath::Max(SafeFinite(W.BrakeDiscTempC[I], 40.f), SafeFinite(W.BrakePadTempC[I], 40.f));

            const float BiteAmt = AxleW * FricLoad * MovingBrake * (0.44f + 0.56f * FMath::Sqrt(FMath::Max(SpeedNorm, 0.f)));
            TargetBrakeBite[Side] += BiteAmt;
            // High-speed groan stays strictly speed-tapered so 140 km/h ABS <250 Hz stays clean while
            // low-speed 1.5-72 km/h hairpin/pit-lane stick-slip groan blooms richly!
            const float LowSpeedGroanWin = FMath::SmoothStep(BrkMat.LowGroanMinKph, BrkMat.LowGroanPeakLoKph, SpeedKph)
                * (1.f - FMath::SmoothStep(BrkMat.LowGroanPeakHiKph, BrkMat.LowGroanFadeOutKph, SpeedKph));
            TargetBrakeGroan[Side] += AxleW * FMath::SmoothStep(0.32f, 0.95f, FricLoad) * MovingBrake * (1.f - 0.85f * FMath::SmoothStep(75.f, 125.f, SpeedKph));
            if (LowSpeedGroanWin > 0.001f && !bCornerLocked)
            {
                const float LowGroanFric = FMath::SmoothStep(0.10f, 0.65f, FricLoad);
                TargetBrakeLowGroan[Side] += AxleW * LowGroanFric * LowSpeedGroanWin;
            }
            if (!bCornerLocked)
            {
                const float WhirW = AxleW * FMath::SmoothStep(0.18f, 0.78f, FricLoad) * FMath::SmoothStep(BA::WhirMinSpeedKph, BA::WhirFullSpeedKph, SpeedKph);
                TargetBrakeWhir[Side] += WhirW;
                if (WhirW > 0.001f)
                {
                    const float RevHz = (WheelOmegaAbs > 1e-3f)
                        ? (WheelOmegaAbs / (2.f * UE_PI))
                        : (SpeedMps / (2.f * UE_PI * BA::DefaultDiscRadiusM));
                    WhirWheelRevHzNum[Side] += RevHz * WhirW;
                    WhirWheelRevHzDen[Side] += WhirW;
                }
            }

            // Audio 1.2 Pillar 2: True physical Cast-Iron vs Carbon-Ceramic thermal squeal window!
            // Cast-Iron GT3: silent at ambient <=48 C, peaks crisp in cold-to-mid 55-290 C window,
            // converges smoothly in golden 330-560 C race window, rises dry & shrill above 620 C fade!
            const float ColdRamp = FMath::SmoothStep(BrkMat.SquealRampLoC, BrkMat.SquealRampHiC, DiscTempC);
            const float HotConverge = FMath::Lerp(1.0f, BrkMat.SquealHotFloorMul,
                FMath::SmoothStep(BrkMat.SquealHotStartC, BrkMat.SquealHotFullC, DiscTempC));
            const float OverheatLift = FMath::Lerp(HotConverge, BrkMat.SquealOverheatMul,
                FMath::SmoothStep(BrkMat.SquealOverheatStartC, BrkMat.SquealOverheatFullC, DiscTempC));
            const float TempGate = ColdRamp * OverheatLift;
            const float PressWindow = FMath::SmoothStep(0.06f, 0.16f, PresNorm) * (1.f - 0.72f * FMath::SmoothStep(0.52f, 0.88f, PresNorm));
            const float SpeedWindow = FMath::SmoothStep(4.f, 22.f, SpeedKph) * (1.f - 0.28f * FMath::SmoothStep(195.f, 290.f, SpeedKph));
            const float SquealAmt = AxleW * BrkMat.SquealGainScale * TempGate * PressWindow * SpeedWindow;
            TargetBrakeSqueal[Side] += SquealAmt;
            if (SquealAmt > 0.001f)
            {
                BrakeTempNum[Side] += DiscTempC * SquealAmt;
                BrakeTempDen[Side] += SquealAmt;
            }
        }
    }

    if (W.bBrakeAbsActive && SpeedKph > BA::AbsMinSpeedKph && !bAbsSideActive[0] && !bAbsSideActive[1])
    {
        bAbsSideActive[0] = bAbsSideActive[1] = true;
        AbsSideDuty[0] = AbsSideDuty[1] = 0.55f;
    }
    for (int32 S = 0; S < 2; ++S)
    {
        if (bAbsSideActive[S] && AbsSideDuty[S] <= 1e-4f)
            AbsSideDuty[S] = 0.45f;
    }

    // Smooth dual-axle & per-side envelopes once per 32-sample sub-block.
    for (int32 A = 0; A < 2; ++A)
    {
        for (int32 S = 0; S < 2; ++S)
        {
            SmoothAsymmetric(D.AxleCarcassGain[A][S], TargetAxleCarcass[A][S], SubTireAtk, SubTireRel);
            SmoothAsymmetric(D.AxleChatterGain[A][S], TargetAxleChatter[A][S], SubTireAtk, SubTireRel);
            SmoothAsymmetric(D.AxleShearGain[A][S],   TargetAxleShear[A][S],   SubTireAtk, SubTireRel);
            SmoothAsymmetric(D.AxleKerbGain[A][S],    TargetAxleKerb[A][S],    SubKerbAtk, SubKerbRel);
            if (bAxleChirpTrigger[A][S])
            {
                D.AxleMicroChirpEnv[A][S] = FMath::Max(D.AxleMicroChirpEnv[A][S], 0.85f);
            }
        }
    }

    D.RollGainL       += SubMed * (TargetRoll[0]       - D.RollGainL);
    D.RollGainR       += SubMed * (TargetRoll[1]       - D.RollGainR);
    SmoothAsymmetric(D.BurnoutGainL,     TargetBurnout[0],     SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.BurnoutGainR,     TargetBurnout[1],     SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.LockupGainL,      TargetLockup[0],      SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.LockupGainR,      TargetLockup[1],      SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.LockShudderGainL, TargetLockShudder[0], SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.LockShudderGainR, TargetLockShudder[1], SubTireAtk, SubTireRel);
    D.GrassGainL      += SubMed * (TargetGrass[0]      - D.GrassGainL);
    D.GrassGainR      += SubMed * (TargetGrass[1]      - D.GrassGainR);
    D.GravelGainL     += SubMed * (TargetGravel[0]     - D.GravelGainL);
    D.GravelGainR     += SubMed * (TargetGravel[1]     - D.GravelGainR);
    D.WetSprayGainL   += SubMed * (TargetWetSpray[0]   - D.WetSprayGainL);
    D.WetSprayGainR   += SubMed * (TargetWetSpray[1]   - D.WetSprayGainR);
    D.WetGrooveGainL  += SubMed * (TargetWetGroove[0]  - D.WetGrooveGainL);
    D.WetGrooveGainR  += SubMed * (TargetWetGroove[1]  - D.WetGrooveGainR);
    D.AquaplaneWashGainL += SubMed * (TargetAquaWash[0] - D.AquaplaneWashGainL);
    D.AquaplaneWashGainR += SubMed * (TargetAquaWash[1] - D.AquaplaneWashGainR);
    D.MarblesGainL    += SubMed * (TargetMarbles[0]    - D.MarblesGainL);
    D.MarblesGainR    += SubMed * (TargetMarbles[1]    - D.MarblesGainR);

    // Wave 2E Pool-Free Persistent L/R Puddle Splash & Whoosh State Machine (exact 0 bypass when dry).
    const bool bAnyPuddleState = (SideMaxPuddleDepthMm[0] > 0.f || SideMaxPuddleDepthMm[1] > 0.f
        || D.PuddleSplashEnvL > 0.f || D.PuddleSplashEnvR > 0.f
        || D.PuddleWhooshL > 0.f || D.PuddleWhooshR > 0.f
        || D.PuddleDebounceL > 0.f || D.PuddleDebounceR > 0.f
        || D.bInPuddleL || D.bInPuddleR);
    if (bAnyPuddleState)
    {
        D.PuddleDebounceL = FMath::Max(0.f, D.PuddleDebounceL - SubDt);
        D.PuddleDebounceR = FMath::Max(0.f, D.PuddleDebounceR - SubDt);
        const float PuddleWhooshAtk = ComputeTauEnvCoef(SubDt, TA::PuddleWhooshAttackSec);
        const float PuddleWhooshRel = ComputeTauEnvCoef(SubDt, TA::PuddleWhooshReleaseSec);
        const float PuddleSpeedScale = FMath::Clamp(SpeedMps / 50.f, 0.f, 1.30f);

        float TargetPuddleWhoosh[2] = {0.f, 0.f};
        auto UpdatePuddleSide = [&](int32 Side, float& SplashEnv, float& SplashAtk, float& Whoosh,
            float& Debounce, float& PrevDepth, bool& bInPuddle)
        {
            const float DepthMm = SideMaxPuddleDepthMm[Side];
            const float LoadAmt = FMath::Min(SideHardLoad[Side], 1.35f);
            const bool bDeepNow = (DepthMm >= TA::PuddleTriggerDepthMm) && (SpeedMps > TA::PuddleMinSpeedMps) && (LoadAmt > 0.01f);
            const bool bRisingEdge = bDeepNow && (!bInPuddle || (DepthMm - PrevDepth >= 1.2f));
            if (bRisingEdge && Debounce <= 0.f)
            {
                const float DepthNorm = FMath::Clamp((DepthMm - 1.1f) / 5.5f, 0.18f, 1.15f);
                const float Amp = FMath::Clamp(DepthNorm * FMath::Max(PuddleSpeedScale, 0.25f) * LoadAmt, 0.15f, 1.35f);
                SplashEnv = FMath::Max(SplashEnv, Amp);
                if (SplashAtk < 0.05f) SplashAtk = 0.05f;
                Debounce = TA::PuddleDebounceSec;
            }
            bInPuddle = (DepthMm >= 1.1f);
            PrevDepth = DepthMm;

            if (DepthMm > 0.8f && SpeedMps > 4.0f && LoadAmt > 0.01f)
            {
                const float DepthGate = FMath::SmoothStep(0.8f, 2.2f, DepthMm);
                const float DepthScale = FMath::Clamp(0.45f + 0.55f * (DepthMm / 6.0f), 0.f, 1.25f);
                const float AquaBoost = 1.f + 0.28f * SideMaxAquaplane[Side];
                TargetPuddleWhoosh[Side] = DepthGate * DepthScale * PuddleSpeedScale * LoadAmt * AquaBoost;
            }
            SmoothAsymmetric(Whoosh, TargetPuddleWhoosh[Side], PuddleWhooshAtk, PuddleWhooshRel);
            if (Whoosh < 1e-5f && TargetPuddleWhoosh[Side] <= 0.f) Whoosh = 0.f;
        };
        UpdatePuddleSide(0, D.PuddleSplashEnvL, D.PuddleSplashAttackL, D.PuddleWhooshL,
            D.PuddleDebounceL, D.PrevPuddleDepthL, D.bInPuddleL);
        UpdatePuddleSide(1, D.PuddleSplashEnvR, D.PuddleSplashAttackR, D.PuddleWhooshR,
            D.PuddleDebounceR, D.PrevPuddleDepthR, D.bInPuddleR);
    }

    SmoothAsymmetric(D.BrakeBiteGainL, TargetBrakeBite[0], SubBrakeAtk, SubBrakeRel);
    SmoothAsymmetric(D.BrakeBiteGainR, TargetBrakeBite[1], SubBrakeAtk, SubBrakeRel);
    D.BrakeGroanGainL    += SubMed * (TargetBrakeGroan[0]    - D.BrakeGroanGainL);
    D.BrakeGroanGainR    += SubMed * (TargetBrakeGroan[1]    - D.BrakeGroanGainR);
    SmoothAsymmetric(D.BrakeLowGroanEnvL, TargetBrakeLowGroan[0], SubBrakeAtk, SubBrakeRel);
    SmoothAsymmetric(D.BrakeLowGroanEnvR, TargetBrakeLowGroan[1], SubBrakeAtk, SubBrakeRel);
    D.BrakeSquealGainL   += SubMed * (TargetBrakeSqueal[0]   - D.BrakeSquealGainL);
    D.BrakeSquealGainR   += SubMed * (TargetBrakeSqueal[1]   - D.BrakeSquealGainR);
    D.BrakeWhirGainL     += SubMed * (TargetBrakeWhir[0]     - D.BrakeWhirGainL);
    D.BrakeWhirGainR     += SubMed * (TargetBrakeWhir[1]     - D.BrakeWhirGainR);

    {
        namespace SA = SuspensionAcoustics;
        const float PackerSustCoef = ComputeRateEnvCoef(SubDt, SA::PackerSustainSmoothHz);
        for (int32 A = 0; A < 2; ++A)
        {
            D.PackerThudSustain[A] += PackerSustCoef * (AxlePackerSustain[A] - D.PackerThudSustain[A]);
            if (D.PackerThudSustain[A] < 1e-4f && AxlePackerSustain[A] <= 0.f) D.PackerThudSustain[A] = 0.f;
            if (AxlePackerPanDen[A] > 1e-4f)
            {
                D.PackerPan[A] = FMath::Clamp(AxlePackerPanNum[A] / AxlePackerPanDen[A], -0.8f, 0.8f);
            }
        }
        const float DamperAtk = ComputeRateEnvCoef(SubDt, 90.f);
        const float DamperRel = ComputeTauEnvCoef(SubDt, SA::DamperValveDecaySec);
        SmoothAsymmetric(D.DamperHissEnvL, SideDamperVel[0], DamperAtk, DamperRel);
        SmoothAsymmetric(D.DamperHissEnvR, SideDamperVel[1], DamperAtk, DamperRel);
        if (D.DamperHissEnvL < 1e-4f && SideDamperVel[0] <= 0.f) D.DamperHissEnvL = 0.f;
        if (D.DamperHissEnvR < 1e-4f && SideDamperVel[1] <= 0.f) D.DamperHissEnvR = 0.f;
    }

    FAudioBusStrip& TireBus = Mixer.Bus(EAudioBus::TiresAndSurface);
    FAudioBusStrip& BrakeBus = Mixer.Bus(EAudioBus::BrakesAndAssists);

    // =========================================================================
    // TIRES & SURFACE BUS (Audio 1.0 Dual-Axle Physical Synthesis)
    // =========================================================================

    // 1) Asphalt tire-tread rolling bed (stereo L/R weighted by ContactGround).
    if (D.RollGainL > TA::ActiveGainEpsilon || D.RollGainR > TA::ActiveGainEpsilon)
    {
        const double StepL = double(FMath::Clamp(TA::RollStepBase + TA::RollStepSpeedSlope * SpeedNorm, TA::RollStepMin, TA::RollStepMax)) * double(RateScale);
        const double StepR = StepL * double(TA::RollRightDetune);
        const float GL = D.RollGainL * TA::RollBedGain;
        const float GR = D.RollGainR * TA::RollBedGain;
        for (int32 I = 0; I < Count; ++I)
        {
            float SL = 0.f, Tmp = 0.f, SR = 0.f;
            if (GL > TA::ActiveSampleEpsilon) SampleLoopCubic(Bank->TrackTireRoll, D.TireRollPosL, StepL, SL, Tmp);
            if (GR > TA::ActiveSampleEpsilon) SampleLoopCubic(Bank->TrackTireRoll, D.TireRollPosR, StepR, Tmp, SR);
            const float OutL = SL * GL;
            const float OutR = SR * GR;
            TireBus.BufL[I] += OutL * TA::SidePanMain + OutR * TA::SidePanCross;
            TireBus.BufR[I] += OutR * TA::SidePanMain + OutL * TA::SidePanCross;
        }
    }

    // 2) Dual-Axle Stereo Physical Tire-at-the-Limit Synthesizer (FrontAxle vs RearAxle kept SEPARATE!):
    //    - Layer 1: Carcass structural scrub/rumble (Front 190-290 Hz vs Rear 118-218 Hz)
    //    - Layer 2: Pre-limit stochastic stick-slip chatter (380-1350 Hz, zero sine LFO!) + ABS/kerb micro-chirp
    //    - Layer 3: Over-peak broadband thermal shear (850-2600 Hz, thermal/wear Q & cutoff evolution)
    const float MicroChirpDecay = FMath::Exp(-Dt / TA::MicroChirpDecaySec);
    const float FrontShearHpCoef = ComputeOnePoleLpCoef(Rate, TA::FrontAxleShearHpHz);

    for (int32 A = 0; A < 2; ++A)
    {
        const bool bFront = (A == 0);
        const bool bAxleActive =
            (D.AxleCarcassGain[A][0] > TA::ActiveGainEpsilon || D.AxleCarcassGain[A][1] > TA::ActiveGainEpsilon ||
             D.AxleChatterGain[A][0] > TA::ActiveGainEpsilon || D.AxleChatterGain[A][1] > TA::ActiveGainEpsilon ||
             D.AxleShearGain[A][0]   > TA::ActiveGainEpsilon || D.AxleShearGain[A][1]   > TA::ActiveGainEpsilon ||
             D.AxleMicroChirpEnv[A][0] > TA::ActiveSampleEpsilon || D.AxleMicroChirpEnv[A][1] > TA::ActiveSampleEpsilon);
        if (!bAxleActive) continue;

        const float PanMain  = bFront ? TA::FrontPanMain  : TA::RearPanMain;
        const float PanCross = bFront ? TA::FrontPanCross : TA::RearPanCross;
        const float CarcHzLo = bFront ? Prof.CarcassFrontHzLo : Prof.CarcassRearHzLo;
        const float CarcHzHi = bFront ? Prof.CarcassFrontHzHi : Prof.CarcassRearHzHi;
        const float CarcQ    = bFront ? TA::CarcassFrontQ : TA::CarcassRearQ;
        const float ChatBase0 = bFront ? Prof.ChatterFrontHz0 : Prof.ChatterRearHz0;
        const float ChatBase1 = bFront ? Prof.ChatterFrontHz1 : Prof.ChatterRearHz1;
        const float ChatBaseQ0 = bFront ? TA::ChatterFrontQ0 : TA::ChatterRearQ0;
        const float ChatBaseQ1 = bFront ? TA::ChatterFrontQ1 : TA::ChatterRearQ1;

        double ScStep[2], SqStep[2];
        float ScLpCoef[2], GrainLpCoef[2], ShearLpCoef[2], ShearLpMix[2], ChatQNorm[2];
        float CarcG[2], ChatG[2], ShearG[2], ChirpBoost[2];

        for (int32 S = 0; S < 2; ++S)
        {
            const float SideDetune = (S == 0) ? 1.0f : 1.024f;
            const float VNorm = AxleVSlipNorm[A][S];
            const float Pitch = AxlePitch[A][S];
            const float Cold = AxleCold[A][S];
            const float Cooked = AxleCooked[A][S];
            const float Grain = AxleGrain[A][S];

            ScStep[S] = double(FMath::Clamp((0.82f + 0.28f * VNorm) * Pitch * SideDetune, 0.68f, 1.60f)) * double(RateScale);
            SqStep[S] = double(FMath::Clamp((0.86f + 0.24f * VNorm + 0.12f * D.AxleShearGain[A][S]) * Pitch * SideDetune, 0.72f, 1.68f)) * double(RateScale);
            ScLpCoef[S] = ComputeScrubLpCoef(Rate, AxleBright[A][S]);
            const float ShearCutoffHz = FMath::Lerp(bFront ? 3600.f : TA::RearAxleShearLpHz, bFront ? 1050.f : 780.f, Cooked);
            ShearLpCoef[S] = ComputeOnePoleLpCoef(Rate, ShearCutoffHz);
            ShearLpMix[S] = bFront ? (0.85f * Cooked) : FMath::Clamp(0.68f + 0.28f * Cooked, 0.f, 0.96f);

            // Stochastic stick-slip grain modulation rate (18-55 Hz bandlimited noise — ZERO sine LFO!).
            const float GrainHz = FMath::Lerp(TA::ChatterGrainHzMin, TA::ChatterGrainHzMax, FMath::Clamp(0.45f * VNorm + 0.35f * Grain + 0.20f * D.AxleChatterGain[A][S], 0.f, 1.f));
            GrainLpCoef[S] = ComputeOnePoleLpCoef(Rate, GrainHz);

            const float TargetCarcHz = FMath::Clamp(FMath::Lerp(CarcHzLo, CarcHzHi, FMath::Clamp(VNorm, 0.f, 1.f)) * SideDetune * (1.f + 0.08f * Cold - 0.14f * Cooked), 95.f, 360.f);
            if (D.AxleCarcassGain[A][S] > TA::ActiveSampleEpsilon && FMath::Abs(TargetCarcHz - D.LastCarcassHz[A][S]) > 6.f)
            {
                D.AxleCarcassBp[A][S].Tune(Rate, TargetCarcHz, CarcQ);
                D.LastCarcassHz[A][S] = TargetCarcHz;
            }

            const float ThermalChatMul = 1.f + 0.14f * Cold - 0.18f * Cooked;
            const float TargetChatHz0 = FMath::Clamp(ChatBase0 * (0.90f + 0.22f * VNorm) * ThermalChatMul * SideDetune, 340.f, 1480.f);
            const float TargetChatHz1 = FMath::Clamp(ChatBase1 * (0.90f + 0.22f * VNorm) * ThermalChatMul * SideDetune, 560.f, 2250.f);
            // Hot/worn ("cooked") tires drop resonator Q smoothly -> greasy, softer slide; Sqrt(QScale) preserves constant RMS energy!
            const float QScale = FMath::Clamp(1.f - Prof.WearDullFactor * Cooked + 0.16f * Grain, 0.58f, 1.30f);
            ChatQNorm[S] = FMath::Sqrt(QScale);
            if ((D.AxleChatterGain[A][S] > TA::ActiveSampleEpsilon || D.AxleMicroChirpEnv[A][S] > TA::ActiveSampleEpsilon)
                && (FMath::Abs(TargetChatHz0 - D.LastChatterHz[A][S]) > 10.f || FMath::Abs(QScale - D.LastChatterQ[A][S]) > 0.08f))
            {
                D.AxleChatterBp0[A][S].Tune(Rate, TargetChatHz0, ChatBaseQ0 * QScale);
                D.AxleChatterBp1[A][S].Tune(Rate, TargetChatHz1, ChatBaseQ1 * QScale);
                D.LastChatterHz[A][S] = TargetChatHz0;
                D.LastChatterQ[A][S] = QScale;
            }

            CarcG[S]  = D.AxleCarcassGain[A][S] * Prof.CarcassGain;
            ChatG[S]  = D.AxleChatterGain[A][S] * Prof.ChatterGain * ChatQNorm[S];
            ShearG[S] = D.AxleShearGain[A][S]   * Prof.ShearGain;
            ChirpBoost[S] = bFront ? 0.52f : 0.38f;
        }

        const bool bRunCarcL = (CarcG[0] > TA::ActiveSampleEpsilon);
        const bool bRunCarcR = (CarcG[1] > TA::ActiveSampleEpsilon);
        const bool bRunChatL = (ChatG[0] > TA::ActiveSampleEpsilon || D.AxleMicroChirpEnv[A][0] > TA::ActiveSampleEpsilon);
        const bool bRunChatR = (ChatG[1] > TA::ActiveSampleEpsilon || D.AxleMicroChirpEnv[A][1] > TA::ActiveSampleEpsilon);
        const bool bRunShrL  = (ShearG[0] > TA::ActiveSampleEpsilon);
        const bool bRunShrR  = (ShearG[1] > TA::ActiveSampleEpsilon);

        for (int32 I = 0; I < Count; ++I)
        {
            float SideOut[2] = {0.f, 0.f};

            for (int32 S = 0; S < 2; ++S)
            {
                const bool bCarc = (S == 0) ? bRunCarcL : bRunCarcR;
                const bool bChat = (S == 0) ? bRunChatL : bRunChatR;
                const bool bShr  = (S == 0) ? bRunShrL  : bRunShrR;
                if (!bCarc && !bChat && !bShr) continue;

                float RawSc = 0.f, Tmp = 0.f;
                if (bCarc || bChat)
                {
                    if (S == 0) SampleLoopCubic(Bank->TrackTireScrub, D.AxleScrubPos[A][0], ScStep[0], RawSc, Tmp);
                    else        SampleLoopCubic(Bank->TrackTireScrub, D.AxleScrubPos[A][1], ScStep[1], Tmp, RawSc);
                    D.AxleScrubLp[A][S] += ScLpCoef[S] * (RawSc - D.AxleScrubLp[A][S]);
                }

                float Out = 0.f;
                if (bCarc)
                {
                    const float CarcRes = D.AxleCarcassBp[A][S].Tick(RawSc * 1.15f + Rng.NextSigned() * 0.25f);
                    Out += (D.AxleScrubLp[A][S] * (bFront ? 0.52f : 0.42f) + CarcRes * (bFront ? 0.72f : 1.18f)) * CarcG[S];
                }

                if (bChat)
                {
                    const float Nz = Rng.NextSigned();
                    D.AxleGrainLp[A][S] += GrainLpCoef[S] * (Nz - D.AxleGrainLp[A][S]);
                    const float GrainEnv = 0.72f + 0.42f * FMath::Clamp(D.AxleGrainLp[A][S] * 4.2f, -0.75f, 1.0f);
                    const float Exc = Nz * 0.62f + RawSc * 0.58f;
                    const float M0 = D.AxleChatterBp0[A][S].Tick(Exc);
                    const float M1 = D.AxleChatterBp1[A][S].Tick(Exc);
                    const float ModalSig = FastTanh((0.72f * M0 + 0.52f * M1) * 1.35f);
                    const float ChirpEnv = D.AxleMicroChirpEnv[A][S];
                    Out += ModalSig * (ChatG[S] * GrainEnv + ChirpEnv * ChirpBoost[S]);
                    if (ChirpEnv > 0.f)
                    {
                        D.AxleMicroChirpEnv[A][S] = ChirpEnv * MicroChirpDecay;
                        if (D.AxleMicroChirpEnv[A][S] < TA::ActiveSampleEpsilon) D.AxleMicroChirpEnv[A][S] = 0.f;
                    }
                }

                if (bShr)
                {
                    float SqS = 0.f;
                    if (S == 0) SampleLoopCubic(Bank->TrackTireSqueal, D.AxleSquealPos[A][0], SqStep[0], SqS, Tmp);
                    else        SampleLoopCubic(Bank->TrackTireSqueal, D.AxleSquealPos[A][1], SqStep[1], Tmp, SqS);
                    if (bFront)
                    {
                        D.AxleShearHpLp[A][S] += FrontShearHpCoef * (SqS - D.AxleShearHpLp[A][S]);
                        SqS -= D.AxleShearHpLp[A][S] * 0.55f;
                    }
                    if (ShearLpMix[S] > 0.01f)
                    {
                        D.AxleShearLp[A][S] += ShearLpCoef[S] * (SqS - D.AxleShearLp[A][S]);
                        SqS = FMath::Lerp(SqS, D.AxleShearLp[A][S], ShearLpMix[S]);
                    }
                    Out += SqS * ShearG[S];
                }

                SideOut[S] = Out;
            }

            TireBus.BufL[I] += SideOut[0] * PanMain + SideOut[1] * PanCross;
            TireBus.BufR[I] += SideOut[1] * PanMain + SideOut[0] * PanCross;
        }
    }

    // 2a) Wave 1B Texture 3: Braking Lockup Dual-Formant Howl + 160-320 Hz Flat-Spot Scrub Shudder
    if (D.LockupGainL > TA::ActiveGainEpsilon || D.LockupGainR > TA::ActiveGainEpsilon ||
        D.LockShudderGainL > TA::ActiveGainEpsilon || D.LockShudderGainR > TA::ActiveGainEpsilon)
    {
        const float LockHzL = FMath::Clamp((LockFreqDen[0] > 1e-4f) ? (LockFreqNum[0] / LockFreqDen[0]) : (TA::LockBaseHzFront * Prof.PitchMul), 520.f, 1450.f);
        const float LockHzR = FMath::Clamp(((LockFreqDen[1] > 1e-4f) ? (LockFreqNum[1] / LockFreqDen[1]) : (TA::LockBaseHzFront * Prof.PitchMul)) * 1.023f, 520.f, 1450.f);
        if (D.LockupGainL > TA::ActiveSampleEpsilon && FMath::Abs(LockHzL - D.LastLockHzL) > 6.f)
        {
            D.LockBp1L.Tune(Rate, LockHzL, TA::LockBp1Q);
            D.LockBp2L.Tune(Rate, FMath::Min(LockHzL * TA::LockBp2Ratio, 2400.f), TA::LockBp2Q);
            D.LastLockHzL = LockHzL;
        }
        if (D.LockupGainR > TA::ActiveSampleEpsilon && FMath::Abs(LockHzR - D.LastLockHzR) > 6.f)
        {
            D.LockBp1R.Tune(Rate, LockHzR, TA::LockBp1Q);
            D.LockBp2R.Tune(Rate, FMath::Min(LockHzR * TA::LockBp2Ratio, 2400.f), TA::LockBp2Q);
            D.LastLockHzR = LockHzR;
        }
        const float ShudderHzL = FMath::Clamp(TA::LockShudderBaseHz + TA::LockShudderSpanHz * SpeedNorm, 160.f, 320.f);
        const float ShudderHzR = FMath::Clamp(ShudderHzL * 1.045f, 160.f, 320.f);
        if (D.LockShudderGainL > TA::ActiveSampleEpsilon && FMath::Abs(ShudderHzL - D.LastLockShudderHzL) > 5.f)
        {
            D.LockShudderBpL.Tune(Rate, ShudderHzL, TA::LockShudderQ);
            D.LastLockShudderHzL = ShudderHzL;
        }
        if (D.LockShudderGainR > TA::ActiveSampleEpsilon && FMath::Abs(ShudderHzR - D.LastLockShudderHzR) > 5.f)
        {
            D.LockShudderBpR.Tune(Rate, ShudderHzR, TA::LockShudderQ);
            D.LastLockShudderHzR = ShudderHzR;
        }
        const float FlutLpCoef = ComputeOnePoleLpCoef(Rate, 16.f + 10.f * SpeedNorm);
        const float LkGL = D.LockupGainL * TA::LockMasterGain;
        const float LkGR = D.LockupGainR * TA::LockMasterGain;
        const float ShGL = D.LockShudderGainL * TA::LockShudderGain;
        const float ShGR = D.LockShudderGainR * TA::LockShudderGain;

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f;
            if (LkGL > TA::ActiveSampleEpsilon || ShGL > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.LockFlutterLpL += FlutLpCoef * (Nz - D.LockFlutterLpL);
                const float FlutL = 0.78f + 0.22f * FMath::Clamp(D.LockFlutterLpL * 3.4f, -1.f, 1.f);
                if (LkGL > TA::ActiveSampleEpsilon)
                {
                    const float ResL = 0.76f * D.LockBp1L.Tick(Nz) + 0.44f * D.LockBp2L.Tick(Nz);
                    SideL += FastTanh(ResL * 1.50f) * FlutL * LkGL;
                }
                if (ShGL > TA::ActiveSampleEpsilon)
                {
                    SideL += FastTanh(D.LockShudderBpL.Tick(Nz * 2.2f) * 1.45f) * FlutL * ShGL;
                }
            }
            if (LkGR > TA::ActiveSampleEpsilon || ShGR > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.LockFlutterLpR += FlutLpCoef * (Nz - D.LockFlutterLpR);
                const float FlutR = 0.78f + 0.22f * FMath::Clamp(D.LockFlutterLpR * 3.4f, -1.f, 1.f);
                if (LkGR > TA::ActiveSampleEpsilon)
                {
                    const float ResR = 0.76f * D.LockBp1R.Tick(Nz) + 0.44f * D.LockBp2R.Tick(Nz);
                    SideR += FastTanh(ResR * 1.50f) * FlutR * LkGR;
                }
                if (ShGR > TA::ActiveSampleEpsilon)
                {
                    SideR += FastTanh(D.LockShudderBpR.Tick(Nz * 2.2f) * 1.45f) * FlutR * ShGR;
                }
            }
            TireBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            TireBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }

    // 2b) Wave 1B Texture 1: Longitudinal Burnout / Wheelspin Roar & Chirp (0 km/h tread-speed pitched)
    if (D.BurnoutGainL > TA::ActiveGainEpsilon || D.BurnoutGainR > TA::ActiveGainEpsilon)
    {
        const float TreadL = (BurnoutTreadDen[0] > 1e-4f) ? (BurnoutTreadNum[0] / BurnoutTreadDen[0]) : 12.f;
        const float TreadR = (BurnoutTreadDen[1] > 1e-4f) ? (BurnoutTreadNum[1] / BurnoutTreadDen[1]) : 12.f;
        const float TempL  = (BurnoutTempDen[0]  > 1e-4f) ? (BurnoutTempNum[0]  / BurnoutTempDen[0])  : 95.f;
        const float TempR  = (BurnoutTempDen[1]  > 1e-4f) ? (BurnoutTempNum[1]  / BurnoutTempDen[1])  : 95.f;
        const float VSlipL = (BurnoutVSlipDen[0] > 1e-4f) ? (BurnoutVSlipNum[0] / BurnoutVSlipDen[0]) : TreadL;
        const float VSlipR = (BurnoutVSlipDen[1] > 1e-4f) ? (BurnoutVSlipNum[1] / BurnoutVSlipDen[1]) : TreadR;
        const float PowerL = (BurnoutPowerDen[0] > 1e-4f) ? (BurnoutPowerNum[0] / BurnoutPowerDen[0]) : 0.f;
        const float PowerR = (BurnoutPowerDen[1] > 1e-4f) ? (BurnoutPowerNum[1] / BurnoutPowerDen[1]) : 0.f;

        const float HeatL = FMath::Clamp((TempL - 75.f) / 95.f, 0.f, 1.f);
        const float HeatR = FMath::Clamp((TempR - 75.f) / 95.f, 0.f, 1.f);
        const float VNormL = FMath::Clamp((VSlipL - 2.5f) / 22.f, 0.f, 1.f);
        const float VNormR = FMath::Clamp((VSlipR - 2.5f) / 22.f, 0.f, 1.f);
        const float PNormL = FMath::Clamp(PowerL / TA::BurnoutPowerRefW, 0.f, 1.f);
        const float PNormR = FMath::Clamp(PowerR / TA::BurnoutPowerRefW, 0.f, 1.f);

        const double BedStepL = double(FMath::Clamp((0.74f + 0.022f * TreadL) * Prof.PitchMul * 0.92f, 0.68f, 1.55f)) * double(RateScale);
        const double BedStepR = double(FMath::Clamp((0.74f + 0.022f * TreadR) * Prof.PitchMul * 0.935f, 0.68f, 1.58f)) * double(RateScale);

        const float BedLpCoefL = ComputeBurnoutLpCoef(Rate, 0.35f * VNormL + 0.40f * HeatL + 0.25f * FMath::Max(PNormL, D.BurnoutGainL));
        const float BedLpCoefR = ComputeBurnoutLpCoef(Rate, 0.35f * VNormR + 0.40f * HeatR + 0.25f * FMath::Max(PNormR, D.BurnoutGainR));

        const float BodyHzL = FMath::Clamp((TA::BurnoutBodyBaseHzL + TA::BurnoutBodySpeedSpanHz * VNormL) * Prof.PitchMul * 0.92f, 210.f, 430.f);
        const float BodyHzR = FMath::Clamp((TA::BurnoutBodyBaseHzR + TA::BurnoutBodySpeedSpanHz * VNormR) * Prof.PitchMul * 0.92f, 210.f, 440.f);
        const float ChirpHzL = FMath::Clamp((TA::BurnoutChirpBaseHzL + TA::BurnoutChirpSpeedSpanHz * VNormL + TA::BurnoutChirpHeatSpanHz * HeatL) * Prof.PitchMul * 0.94f, 650.f, 1180.f);
        const float ChirpHzR = FMath::Clamp((TA::BurnoutChirpBaseHzR + TA::BurnoutChirpSpeedSpanHz * VNormR + TA::BurnoutChirpHeatSpanHz * HeatR) * Prof.PitchMul * 0.94f, 650.f, 1180.f);

        if (D.BurnoutGainL > TA::ActiveSampleEpsilon && FMath::Abs(BodyHzL - D.LastBurnoutBodyHzL) > 5.f)
        {
            D.BurnoutBodyBpL.Tune(Rate, BodyHzL, TA::BurnoutBodyQ);
            D.LastBurnoutBodyHzL = BodyHzL;
        }
        if (D.BurnoutGainR > TA::ActiveSampleEpsilon && FMath::Abs(BodyHzR - D.LastBurnoutBodyHzR) > 5.f)
        {
            D.BurnoutBodyBpR.Tune(Rate, BodyHzR, TA::BurnoutBodyQ);
            D.LastBurnoutBodyHzR = BodyHzR;
        }
        if (D.BurnoutGainL > TA::ActiveSampleEpsilon && FMath::Abs(ChirpHzL - D.LastBurnoutChirpHzL) > 7.f)
        {
            D.BurnoutChirpBpL.Tune(Rate, ChirpHzL, TA::BurnoutChirpQ);
            D.LastBurnoutChirpHzL = ChirpHzL;
        }
        if (D.BurnoutGainR > TA::ActiveSampleEpsilon && FMath::Abs(ChirpHzR - D.LastBurnoutChirpHzR) > 7.f)
        {
            D.BurnoutChirpBpR.Tune(Rate, ChirpHzR, TA::BurnoutChirpQ);
            D.LastBurnoutChirpHzR = ChirpHzR;
        }

        const float BurnFlutCoefL = ComputeOnePoleLpCoef(Rate, 14.f + 10.f * VNormL);
        const float BurnFlutCoefR = ComputeOnePoleLpCoef(Rate, 14.f + 10.f * VNormR);
        const float BGL = D.BurnoutGainL * TA::BurnoutMasterGain;
        const float BGR = D.BurnoutGainR * TA::BurnoutMasterGain;
        const float ChirpMixL = (0.34f + 0.30f * HeatL + 0.18f * VNormL) * Prof.SquealMul;
        const float ChirpMixR = (0.34f + 0.30f * HeatR + 0.18f * VNormR) * Prof.SquealMul;

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f, Tmp = 0.f;
            if (BGL > TA::ActiveSampleEpsilon)
            {
                float RawScrubL = 0.f;
                SampleLoopCubic(Bank->TrackTireScrub, D.BurnoutScrubPosL, BedStepL, RawScrubL, Tmp);
                D.BurnoutBedLpL += BedLpCoefL * (RawScrubL - D.BurnoutBedLpL);
                const float Nz = Rng.NextSigned();
                D.BurnoutFlutterLpL += BurnFlutCoefL * (Nz - D.BurnoutFlutterLpL);
                const float Flut = 0.80f + 0.20f * FMath::Clamp(D.BurnoutFlutterLpL * 3.4f, -1.f, 1.f);
                const float Body = D.BurnoutBodyBpL.Tick(Nz * 0.78f + RawScrubL * 0.58f) * 0.96f;
                const float Chirp = D.BurnoutChirpBpL.Tick(Nz * 0.75f + RawScrubL * 0.45f) * ChirpMixL;
                SideL = FastTanh((D.BurnoutBedLpL * 0.96f + Body + Chirp) * 1.25f) * Flut * BGL;
            }
            if (BGR > TA::ActiveSampleEpsilon)
            {
                float RawScrubR = 0.f;
                SampleLoopCubic(Bank->TrackTireScrub, D.BurnoutScrubPosR, BedStepR, Tmp, RawScrubR);
                D.BurnoutBedLpR += BedLpCoefR * (RawScrubR - D.BurnoutBedLpR);
                const float Nz = Rng.NextSigned();
                D.BurnoutFlutterLpR += BurnFlutCoefR * (Nz - D.BurnoutFlutterLpR);
                const float Flut = 0.80f + 0.20f * FMath::Clamp(D.BurnoutFlutterLpR * 3.4f, -1.f, 1.f);
                const float Body = D.BurnoutBodyBpR.Tick(Nz * 0.78f + RawScrubR * 0.58f) * 0.96f;
                const float Chirp = D.BurnoutChirpBpR.Tick(Nz * 0.75f + RawScrubR * 0.45f) * ChirpMixR;
                SideR = FastTanh((D.BurnoutBedLpR * 0.96f + Body + Chirp) * 1.25f) * Flut * BGR;
            }
            TireBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            TireBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }

    // 3) Audio 1.0 Decoupled Kerb Engine:
    //    (a) Speed-locked serrated rib impulse train (rebuilt TrackKerbRumble, zero 75 Hz sine drone)
    //    (b) Speed-independent fixed-frequency chassis thud resonators (Front 86 Hz / Rear 68 Hz)
    const bool bAnyKerb =
        (D.AxleKerbGain[0][0] > TA::ActiveGainEpsilon || D.AxleKerbGain[0][1] > TA::ActiveGainEpsilon ||
         D.AxleKerbGain[1][0] > TA::ActiveGainEpsilon || D.AxleKerbGain[1][1] > TA::ActiveGainEpsilon);
    if (bAnyKerb)
    {
        const float RibPitchM = FMath::Clamp(SafeFinite(W.KerbRibPitchM, TA::KerbDefaultRibPitchM), TA::KerbMinRibPitchM, TA::KerbMaxRibPitchM);
        const double KerbStep = double(FMath::Clamp((SpeedMps / RibPitchM) / TA::KerbNominalRibsPerSec, TA::KerbStepMin, TA::KerbStepMax)) * double(RateScale);
        const float RibEnvCoef = ComputeOnePoleLpCoef(Rate, 180.f);

        const float GLTotal = D.AxleKerbGain[0][0] + D.AxleKerbGain[1][0];
        const float GRTotal = D.AxleKerbGain[0][1] + D.AxleKerbGain[1][1];
        for (int32 I = 0; I < Count; ++I)
        {
            float KL = 0.f, KR = 0.f, Tmp = 0.f;
            if (GLTotal > TA::ActiveSampleEpsilon) SampleLoopCubic(Bank->TrackKerbRumble, D.KerbPosL, KerbStep, KL, Tmp);
            if (GRTotal > TA::ActiveSampleEpsilon) SampleLoopCubic(Bank->TrackKerbRumble, D.KerbPosR, KerbStep * double(TA::KerbRightDetune), Tmp, KR);

            float OutL = 0.f, OutR = 0.f;
            for (int32 A = 0; A < 2; ++A)
            {
                const float gL = D.AxleKerbGain[A][0];
                const float gR = D.AxleKerbGain[A][1];
                if (gL > TA::ActiveSampleEpsilon)
                {
                    const float AbsK = FMath::Abs(KL);
                    D.AxleKerbRibEnv[A][0] += RibEnvCoef * (AbsK - D.AxleKerbRibEnv[A][0]);
                    // Zero-mean broadband impact-gated noise decouples fixed modal chassis pitch (82/68 Hz)
                    // completely from the speed-locked rib repetition harmonic (33..122 Hz)!
                    const float PulseL = FMath::Max(AbsK - D.AxleKerbRibEnv[A][0], 0.f) * AxleKerbRelief[A][0];
                    const float ExcL = PulseL * Rng.NextSigned() * 4.6f;
                    const float ThudL = D.AxleKerbChassisBp[A][0].Tick(ExcL) * TA::KerbChassisThudGain;
                    OutL += (KL * TA::KerbRibGain + ThudL) * gL;
                }
                if (gR > TA::ActiveSampleEpsilon)
                {
                    const float AbsK = FMath::Abs(KR);
                    D.AxleKerbRibEnv[A][1] += RibEnvCoef * (AbsK - D.AxleKerbRibEnv[A][1]);
                    const float PulseR = FMath::Max(AbsK - D.AxleKerbRibEnv[A][1], 0.f) * AxleKerbRelief[A][1];
                    const float ExcR = PulseR * Rng.NextSigned() * 4.6f;
                    const float ThudR = D.AxleKerbChassisBp[A][1].Tick(ExcR) * TA::KerbChassisThudGain;
                    OutR += (KR * TA::KerbRibGain + ThudR) * gR;
                }
            }
            TireBus.BufL[I] += OutL * TA::KerbPanMain + OutR * TA::KerbPanCross;
            TireBus.BufR[I] += OutR * TA::KerbPanMain + OutL * TA::KerbPanCross;
        }
    }

    // 4) Stereo Real-Surface Grass / Turf Rolling & Wheelspin Spray
    if (D.GrassGainL > TA::ActiveGainEpsilon || D.GrassGainR > TA::ActiveGainEpsilon)
    {
        const double TurfStepL = double(FMath::Clamp(0.70f + 0.55f * GrassSpeedNormSide[0], 0.68f, 1.35f)) * double(RateScale);
        const double TurfStepR = double(FMath::Clamp(0.70f + 0.55f * GrassSpeedNormSide[1], 0.68f, 1.35f)) * double(RateScale) * 1.015;
        const float GL = D.GrassGainL * TA::GrassBedGain;
        const float GR = D.GrassGainR * TA::GrassBedGain;
        for (int32 I = 0; I < Count; ++I)
        {
            float TL = 0.f, TR = 0.f, Tmp = 0.f;
            if (GL > TA::ActiveSampleEpsilon) SampleLoopCubic(Bank->TrackGrassTurf, D.GrassPosL, TurfStepL, TL, Tmp);
            if (GR > TA::ActiveSampleEpsilon) SampleLoopCubic(Bank->TrackGrassTurf, D.GrassPosR, TurfStepR, Tmp, TR);
            const float OutL = TL * GL;
            const float OutR = TR * GR;
            TireBus.BufL[I] += OutL * TA::SidePanMain + OutR * TA::SidePanCross;
            TireBus.BufR[I] += OutR * TA::SidePanMain + OutL * TA::SidePanCross;
        }
    }

    // 5) Stereo Real-Surface Gravel Trap + Enriched 1.8-5.6 kHz Hard Pebble-Ping Wheelwell Chatter
    if (D.GravelGainL > TA::ActiveGainEpsilon || D.GravelGainR > TA::ActiveGainEpsilon || D.PingEnvL > 0.001f || D.PingEnvR > 0.001f)
    {
        const double GrStepL = double(FMath::Clamp(0.80f + 0.55f * GravelSpeedNormSide[0], 0.75f, 1.50f)) * double(RateScale);
        const double GrStepR = double(FMath::Clamp(0.80f + 0.55f * GravelSpeedNormSide[1], 0.75f, 1.50f)) * double(RateScale) * 1.018;
        const float GL = D.GravelGainL * TA::GravelBedGain;
        const float GR = D.GravelGainR * TA::GravelBedGain;

        const float PingRateL = (TA::GravelPingBaseRateHz + TA::GravelPingSpeedRateHz * GravelSpeedNormSide[0]) * SubDt;
        const float PingRateR = (TA::GravelPingBaseRateHz + TA::GravelPingSpeedRateHz * GravelSpeedNormSide[1]) * SubDt;
        if (D.GravelGainL > 0.03f && D.PingEnvL < 0.25f && Rng.NextUnit() < PingRateL * FMath::Min(D.GravelGainL * 1.5f, 1.f))
        {
            D.PingEnvL = (0.35f + 0.65f * Rng.NextUnit()) * FMath::Min(D.GravelGainL, 1.1f);
            D.PingClickEnvL = D.PingEnvL;
            D.PingFreqL = TA::GravelPingFreqMinHz + TA::GravelPingFreqSpanHz * Rng.NextUnit();
            D.PingDecayL = FMath::Exp(-Dt / (TA::GravelPingDecayMinSec + TA::GravelPingDecaySpanSec * Rng.NextUnit()));
            D.PingPhaseL = 0.f;
        }
        if (D.GravelGainR > 0.03f && D.PingEnvR < 0.25f && Rng.NextUnit() < PingRateR * FMath::Min(D.GravelGainR * 1.5f, 1.f))
        {
            D.PingEnvR = (0.35f + 0.65f * Rng.NextUnit()) * FMath::Min(D.GravelGainR, 1.1f);
            D.PingClickEnvR = D.PingEnvR;
            D.PingFreqR = TA::GravelPingFreqMinHz + TA::GravelPingFreqSpanHz * Rng.NextUnit();
            D.PingDecayR = FMath::Exp(-Dt / (TA::GravelPingDecayMinSec + TA::GravelPingDecaySpanSec * Rng.NextUnit()));
            D.PingPhaseR = 0.f;
        }
        const float PingStepL = D.PingFreqL * Dt;
        const float PingStepR = D.PingFreqR * Dt;
        const float ClickDecay = FMath::Exp(-Dt / TA::GravelClickDecaySec);

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f, Tmp = 0.f;
            if (GL > TA::ActiveSampleEpsilon)
            {
                float SampleL = 0.f;
                SampleLoopCubic(Bank->TrackGravelLoose, D.GravelPosL, GrStepL, SampleL, Tmp);
                SideL += SampleL * GL;
            }
            if (GR > TA::ActiveSampleEpsilon)
            {
                float SampleR = 0.f;
                SampleLoopCubic(Bank->TrackGravelLoose, D.GravelPosR, GrStepR, Tmp, SampleR);
                SideR += SampleR * GR;
            }
            if (D.PingEnvL > TA::ActiveSampleEpsilon)
            {
                D.PingPhaseL += PingStepL;
                if (D.PingPhaseL >= 1.f) D.PingPhaseL -= 1.f;
                SideL += Rng.NextSigned() * D.PingClickEnvL * 0.22f
                       + FMath::Sin(2.f * UE_PI * D.PingPhaseL) * (0.55f + 0.45f * Rng.NextSigned()) * D.PingEnvL * 0.16f;
                D.PingEnvL *= D.PingDecayL;
                D.PingClickEnvL *= ClickDecay;
            }
            if (D.PingEnvR > TA::ActiveSampleEpsilon)
            {
                D.PingPhaseR += PingStepR;
                if (D.PingPhaseR >= 1.f) D.PingPhaseR -= 1.f;
                SideR += Rng.NextSigned() * D.PingClickEnvR * 0.22f
                       + FMath::Sin(2.f * UE_PI * D.PingPhaseR) * (0.55f + 0.45f * Rng.NextSigned()) * D.PingEnvR * 0.16f;
                D.PingEnvR *= D.PingDecayR;
                D.PingClickEnvR *= ClickDecay;
            }
            TireBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            TireBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }

    // 5b) Audio 1.0 Marbles Pickup (Off-Line Rubber Debris -> Soft 1.2-3.4 kHz Wheel-Arch Ticks + 380 Hz Carbon Arch Thump)
    if (D.MarblesGainL > TA::ActiveGainEpsilon || D.MarblesGainR > TA::ActiveGainEpsilon ||
        D.MarbleEnvL > TA::ActiveSampleEpsilon || D.MarbleEnvR > TA::ActiveSampleEpsilon)
    {
        const float MarbleRate = (TA::MarblesTickBaseRateHz + TA::MarblesTickSpeedRateHz * SpeedNorm) * SubDt;
        if (D.MarblesGainL > 0.015f && D.MarbleEnvL < 0.20f && Rng.NextUnit() < MarbleRate * FMath::Min(D.MarblesGainL * 1.4f, 1.f))
        {
            D.MarbleEnvL = (0.40f + 0.60f * Rng.NextUnit()) * FMath::Min(D.MarblesGainL, 1.1f);
            D.MarbleFreqL = TA::MarblesFreqMinHz + TA::MarblesFreqSpanHz * Rng.NextUnit();
            D.MarbleDecayL = FMath::Exp(-Dt / (TA::MarblesTickDecayMinSec + TA::MarblesTickDecaySpanSec * Rng.NextUnit()));
            D.MarblePhaseL = 0.f;
            D.MarbleThumpPhaseL = 0.f;
        }
        if (D.MarblesGainR > 0.015f && D.MarbleEnvR < 0.20f && Rng.NextUnit() < MarbleRate * FMath::Min(D.MarblesGainR * 1.4f, 1.f))
        {
            D.MarbleEnvR = (0.40f + 0.60f * Rng.NextUnit()) * FMath::Min(D.MarblesGainR, 1.1f);
            D.MarbleFreqR = TA::MarblesFreqMinHz + TA::MarblesFreqSpanHz * Rng.NextUnit();
            D.MarbleDecayR = FMath::Exp(-Dt / (TA::MarblesTickDecayMinSec + TA::MarblesTickDecaySpanSec * Rng.NextUnit()));
            D.MarblePhaseR = 0.f;
            D.MarbleThumpPhaseR = 0.f;
        }
        const float MStepL = D.MarbleFreqL * Dt;
        const float MStepR = D.MarbleFreqR * Dt;
        const float ArchStep = TA::MarblesArchThumpHz * Dt;

        for (int32 I = 0; I < Count; ++I)
        {
            float OutL = 0.f, OutR = 0.f;
            if (D.MarbleEnvL > TA::ActiveSampleEpsilon)
            {
                D.MarblePhaseL += MStepL;
                if (D.MarblePhaseL >= 1.f) D.MarblePhaseL -= 1.f;
                D.MarbleThumpPhaseL += ArchStep;
                if (D.MarbleThumpPhaseL >= 1.f) D.MarbleThumpPhaseL -= 1.f;
                const float SoftTap = FMath::Sin(2.f * UE_PI * D.MarblePhaseL) * (0.70f + 0.30f * Rng.NextSigned());
                const float ArchThump = FMath::Sin(2.f * UE_PI * D.MarbleThumpPhaseL) * 0.42f;
                OutL = (SoftTap + ArchThump) * D.MarbleEnvL * TA::MarblesMasterGain;
                D.MarbleEnvL *= D.MarbleDecayL;
                if (D.MarbleEnvL < TA::ActiveSampleEpsilon) D.MarbleEnvL = 0.f;
            }
            if (D.MarbleEnvR > TA::ActiveSampleEpsilon)
            {
                D.MarblePhaseR += MStepR;
                if (D.MarblePhaseR >= 1.f) D.MarblePhaseR -= 1.f;
                D.MarbleThumpPhaseR += ArchStep;
                if (D.MarbleThumpPhaseR >= 1.f) D.MarbleThumpPhaseR -= 1.f;
                const float SoftTap = FMath::Sin(2.f * UE_PI * D.MarblePhaseR) * (0.70f + 0.30f * Rng.NextSigned());
                const float ArchThump = FMath::Sin(2.f * UE_PI * D.MarbleThumpPhaseR) * 0.42f;
                OutR = (SoftTap + ArchThump) * D.MarbleEnvR * TA::MarblesMasterGain;
                D.MarbleEnvR *= D.MarbleDecayR;
                if (D.MarbleEnvR < TA::ActiveSampleEpsilon) D.MarbleEnvR = 0.f;
            }
            TireBus.BufL[I] += OutL * TA::SidePanMain + OutR * TA::SidePanCross;
            TireBus.BufR[I] += OutR * TA::SidePanMain + OutL * TA::SidePanCross;
        }
    }

    // 6) Wet-Asphalt Dual-Band Pink Hiss + Puddle Splash/Whoosh + Audio 1.0 WHB Drainage Groove & Aquaplane Wash
    //    Uses dedicated RainDsp.Rng so dry audio & FVoice::Rng sequence remain 100% bit-identical!
    const bool bRunWetHiss   = (D.WetSprayGainL > TA::ActiveGainEpsilon || D.WetSprayGainR > TA::ActiveGainEpsilon);
    const bool bRunWetGroove = (D.WetGrooveGainL > TA::ActiveGainEpsilon || D.WetGrooveGainR > TA::ActiveGainEpsilon);
    const bool bRunAquaWash  = (D.AquaplaneWashGainL > TA::ActiveGainEpsilon || D.AquaplaneWashGainR > TA::ActiveGainEpsilon);
    const bool bRunPuddle    = (D.PuddleSplashEnvL > TA::ActiveGainEpsilon || D.PuddleSplashEnvR > TA::ActiveGainEpsilon
        || D.PuddleWhooshL > TA::ActiveGainEpsilon || D.PuddleWhooshR > TA::ActiveGainEpsilon);
    if (bRunWetHiss || bRunWetGroove || bRunAquaWash || bRunPuddle)
    {
        const float BodyHpCoef = ComputeOnePoleLpCoef(Rate, TA::WetBodyHpHz);
        const float BodyLpCoef = ComputeOnePoleLpCoef(Rate, TA::WetBodyLpHz);
        const float SprayHpCoef = ComputeOnePoleLpCoef(Rate, TA::WetSprayHpHz);
        const float SprayLpCoef = ComputeOnePoleLpCoef(Rate, TA::WetSprayLpHz);
        const float HoodLpCoef = ComputeOnePoleLpCoef(Rate, TA::HoodWetArchLpHz);
        const float HoodBlend = Unit(State.Hood);
        const float GL = D.WetSprayGainL * TA::WetHissMasterGain;
        const float GR = D.WetSprayGainR * TA::WetHissMasterGain;

        if (bRunWetGroove)
        {
            const float GrooveHzL = FMath::Clamp(FMath::Lerp(TA::WetGrooveHzMin, TA::WetGrooveHzMax, SpeedNorm), TA::WetGrooveHzMin, TA::WetGrooveHzMax);
            const float GrooveHzR = FMath::Clamp(GrooveHzL * 1.04f, TA::WetGrooveHzMin, TA::WetGrooveHzMax + 25.f);
            if (FMath::Abs(GrooveHzL - D.LastWetGrooveHzL) > 8.f)
            {
                D.WetGrooveBpL.Tune(Rate, GrooveHzL, TA::WetGrooveQ);
                D.LastWetGrooveHzL = GrooveHzL;
            }
            if (FMath::Abs(GrooveHzR - D.LastWetGrooveHzR) > 8.f)
            {
                D.WetGrooveBpR.Tune(Rate, GrooveHzR, TA::WetGrooveQ);
                D.LastWetGrooveHzR = GrooveHzR;
            }
        }

        const float SplashDecay = FMath::Exp(-Dt / TA::PuddleSplashDecaySec);
        const float SplashAtkCoef = ComputeTauEnvCoef(Dt, TA::PuddleSplashAttackSec);

        for (int32 I = 0; I < Count; ++I)
        {
            const float NL = RainDsp.Rng.NextSigned();
            const float NR = RainDsp.Rng.NextSigned();

            D.WetPink0L = 0.99765f * D.WetPink0L + NL * 0.0990460f;
            D.WetPink1L = 0.96300f * D.WetPink1L + NL * 0.2965164f;
            D.WetPink2L = 0.57000f * D.WetPink2L + NL * 1.0526913f;
            const float PinkL = (D.WetPink0L + D.WetPink1L + D.WetPink2L + NL * 0.1848f) * 0.14f;

            D.WetPink0R = 0.99765f * D.WetPink0R + NR * 0.0990460f;
            D.WetPink1R = 0.96300f * D.WetPink1R + NR * 0.2965164f;
            D.WetPink2R = 0.57000f * D.WetPink2R + NR * 1.0526913f;
            const float PinkR = (D.WetPink0R + D.WetPink1R + D.WetPink2R + NR * 0.1848f) * 0.14f;

            float OutL = 0.f, OutR = 0.f;

            if (bRunWetHiss)
            {
                D.WetBodyHpLpL += BodyHpCoef * (PinkL - D.WetBodyHpLpL);
                D.WetBodyLpL += BodyLpCoef * ((PinkL - D.WetBodyHpLpL) - D.WetBodyLpL);
                const float SpraySrcL = 0.55f * PinkL + 0.45f * NL;
                D.WetHpLpL += SprayHpCoef * (SpraySrcL - D.WetHpLpL);
                D.WetBandLpL += SprayLpCoef * ((SpraySrcL - D.WetHpLpL) - D.WetBandLpL);
                float HissL = (D.WetBodyLpL * 1.45f + D.WetBandLpL * 1.25f) * GL;

                D.WetBodyHpLpR += BodyHpCoef * (PinkR - D.WetBodyHpLpR);
                D.WetBodyLpR += BodyLpCoef * ((PinkR - D.WetBodyHpLpR) - D.WetBodyLpR);
                const float SpraySrcR = 0.55f * PinkR + 0.45f * NR;
                D.WetHpLpR += SprayHpCoef * (SpraySrcR - D.WetHpLpR);
                D.WetBandLpR += SprayLpCoef * ((SpraySrcR - D.WetHpLpR) - D.WetBandLpR);
                float HissR = (D.WetBodyLpR * 1.45f + D.WetBandLpR * 1.25f) * GR;

                if (HoodBlend > 0.01f)
                {
                    D.WetHoodLpL += HoodLpCoef * (HissL - D.WetHoodLpL);
                    D.WetHoodLpR += HoodLpCoef * (HissR - D.WetHoodLpR);
                    HissL = FMath::Lerp(HissL, D.WetHoodLpL, HoodBlend);
                    HissR = FMath::Lerp(HissR, D.WetHoodLpR, HoodBlend);
                }
                else
                {
                    D.WetHoodLpL = HissL;
                    D.WetHoodLpR = HissR;
                }
                OutL += HissL;
                OutR += HissR;
            }

            if (bRunWetGroove)
            {
                if (D.WetGrooveGainL > TA::ActiveSampleEpsilon)
                    OutL += D.WetGrooveBpL.Tick(PinkL * 2.1f + NL * 0.25f) * D.WetGrooveGainL * TA::WetGrooveGain;
                if (D.WetGrooveGainR > TA::ActiveSampleEpsilon)
                    OutR += D.WetGrooveBpR.Tick(PinkR * 2.1f + NR * 0.25f) * D.WetGrooveGainR * TA::WetGrooveGain;
            }

            if (bRunAquaWash)
            {
                if (D.AquaplaneWashGainL > TA::ActiveSampleEpsilon)
                    OutL += D.AquaplaneWashBpL.Tick(PinkL * 2.3f + NL * 0.35f) * D.AquaplaneWashGainL * TA::AquaplaneWashGain;
                if (D.AquaplaneWashGainR > TA::ActiveSampleEpsilon)
                    OutR += D.AquaplaneWashBpR.Tick(PinkR * 2.3f + NR * 0.35f) * D.AquaplaneWashGainR * TA::AquaplaneWashGain;
            }

            if (bRunPuddle)
            {
                if (D.PuddleSplashEnvL > TA::ActiveSampleEpsilon || D.PuddleWhooshL > TA::ActiveSampleEpsilon)
                {
                    D.PuddleSplashAttackL += SplashAtkCoef * (1.f - D.PuddleSplashAttackL);
                    const float SplashL = D.PuddleSplashEnvL * D.PuddleSplashAttackL;
                    const float WhooshSigL = D.PuddleWhooshBpL.Tick(PinkL * 2.2f + NL * 0.35f) * (D.PuddleWhooshL * 0.46f + SplashL * 0.54f);
                    const float BurstSigL = D.PuddleSplashBpL.Tick(NL * 0.65f + PinkL * 0.90f) * (SplashL * 0.34f);
                    OutL += FastTanh((WhooshSigL + BurstSigL) * 1.25f) * 0.85f;
                    D.PuddleSplashEnvL *= SplashDecay;
                    if (D.PuddleSplashEnvL < TA::ActiveSampleEpsilon) { D.PuddleSplashEnvL = 0.f; D.PuddleSplashAttackL = 0.f; }
                }
                if (D.PuddleSplashEnvR > TA::ActiveSampleEpsilon || D.PuddleWhooshR > TA::ActiveSampleEpsilon)
                {
                    D.PuddleSplashAttackR += SplashAtkCoef * (1.f - D.PuddleSplashAttackR);
                    const float SplashR = D.PuddleSplashEnvR * D.PuddleSplashAttackR;
                    const float WhooshSigR = D.PuddleWhooshBpR.Tick(PinkR * 2.2f + NR * 0.35f) * (D.PuddleWhooshR * 0.46f + SplashR * 0.54f);
                    const float BurstSigR = D.PuddleSplashBpR.Tick(NR * 0.65f + PinkR * 0.90f) * (SplashR * 0.34f);
                    OutR += FastTanh((WhooshSigR + BurstSigR) * 1.25f) * 0.85f;
                    D.PuddleSplashEnvR *= SplashDecay;
                    if (D.PuddleSplashEnvR < TA::ActiveSampleEpsilon) { D.PuddleSplashEnvR = 0.f; D.PuddleSplashAttackR = 0.f; }
                }
            }

            TireBus.BufL[I] += OutL * TA::WetPanMain + OutR * TA::WetPanCross;
            TireBus.BufR[I] += OutR * TA::WetPanMain + OutL * TA::WetPanCross;
        }
    }

    // 7) Audio 1.0 Perspective Conduction Matrix (Chase vs Hood/Cockpit Carbon-Tub Conduction):
    //    Hood/Cockpit boosts structural <= 380 Hz carcass/kerb conduction (+3.5 dB) while smoothly
    //    taming > 3.8 kHz airborne shriek. Zero extra cycles when Chase (Hood <= 0.01)!
    const float HoodPersp = Unit(State.Hood);
    if (HoodPersp > 0.01f)
    {
        const float LowCondCoef = ComputeOnePoleLpCoef(Rate, TA::HoodLowConductCutoffHz);
        const float AirSoftCoef = ComputeOnePoleLpCoef(Rate, TA::HoodAirborneSoftenHz);
        const float LowBoost = TA::HoodLowConductBoostLin * Prof.HoodLowConductScale * HoodPersp;
        const float AirBlend = Prof.HoodAirSoftenBlend * HoodPersp;
        for (int32 I = 0; I < Count; ++I)
        {
            const float InL = TireBus.BufL[I];
            const float InR = TireBus.BufR[I];
            D.TireHoodLowLpL += LowCondCoef * (InL - D.TireHoodLowLpL);
            D.TireHoodLowLpR += LowCondCoef * (InR - D.TireHoodLowLpR);
            const float CondL = InL + D.TireHoodLowLpL * LowBoost;
            const float CondR = InR + D.TireHoodLowLpR * LowBoost;
            D.TireHoodAirLpL += AirSoftCoef * (CondL - D.TireHoodAirLpL);
            D.TireHoodAirLpR += AirSoftCoef * (CondR - D.TireHoodAirLpR);
            TireBus.BufL[I] = FMath::Lerp(CondL, D.TireHoodAirLpL, AirBlend);
            TireBus.BufR[I] = FMath::Lerp(CondR, D.TireHoodAirLpR, AirBlend);
        }
    }

    // =========================================================================
    // AUDIO 1.2 PILLAR 2: CELLASTO PACKER 42-95 Hz MONOCOQUE THUD & DAMPER HISS
    // Zero-cost idle bypass when BumpStopForceN == 0 & |SuspVelMps| < 0.40 m/s!
    // =========================================================================
    {
        namespace SA = SuspensionAcoustics;
        const bool bRunPacker = (D.PackerThudEnv[0] > 1e-4f || D.PackerThudEnv[1] > 1e-4f
            || D.PackerThudSustain[0] > 0.01f || D.PackerThudSustain[1] > 0.01f);
        const bool bRunDamper = (D.DamperHissEnvL > 0.002f || D.DamperHissEnvR > 0.002f);
        if (bRunPacker || bRunDamper)
        {
            FAudioBusStrip& ImpBus = Mixer.Bus(EAudioBus::ImpactsAndScrapes);
            const float HoodConduct = 1.f + SA::PackerHoodConductBoost * Unit(State.Hood);
            const float PackerDecay = FMath::Exp(-Dt / SA::PackerImpulseDecaySec);
            const float DamperGainL = D.DamperHissEnvL * SA::DamperValveGain * FMath::Lerp(1.f, 1.35f, Unit(State.Hood));
            const float DamperGainR = D.DamperHissEnvR * SA::DamperValveGain * FMath::Lerp(1.f, 1.35f, Unit(State.Hood));
            const float PanL0 = 0.707f * (1.f - 0.35f * D.PackerPan[0]);
            const float PanR0 = 0.707f * (1.f + 0.35f * D.PackerPan[0]);
            const float PanL1 = 0.707f * (1.f - 0.35f * D.PackerPan[1]);
            const float PanR1 = 0.707f * (1.f + 0.35f * D.PackerPan[1]);

            for (int32 I = 0; I < Count; ++I)
            {
                float OutL = 0.f, OutR = 0.f;
                if (bRunPacker)
                {
                    if (D.PackerThudEnv[0] > 1e-4f || D.PackerThudSustain[0] > 0.01f)
                    {
                        const float Nz = Rng.NextSigned();
                        const float Drive0 = D.PackerThudEnv[0] * SA::PackerMasterGain
                            + D.PackerThudSustain[0] * SA::PackerSustainGain;
                        const float Body0 = D.PackerBodyBp[0].Tick(Nz * 2.4f) * 1.35f
                            + D.PackerHarmBp[0].Tick(Nz * 1.6f) * 0.48f;
                        const float Sig0 = FastTanh(Body0 * 1.3f) * Drive0 * HoodConduct;
                        OutL += Sig0 * PanL0;
                        OutR += Sig0 * PanR0;
                        D.PackerThudEnv[0] *= PackerDecay;
                        if (D.PackerThudEnv[0] < 1e-4f) D.PackerThudEnv[0] = 0.f;
                    }
                    if (D.PackerThudEnv[1] > 1e-4f || D.PackerThudSustain[1] > 0.01f)
                    {
                        const float Nz = Rng.NextSigned();
                        const float Drive1 = D.PackerThudEnv[1] * SA::PackerMasterGain
                            + D.PackerThudSustain[1] * SA::PackerSustainGain;
                        const float Body1 = D.PackerBodyBp[1].Tick(Nz * 2.4f) * 1.40f
                            + D.PackerHarmBp[1].Tick(Nz * 1.6f) * 0.45f;
                        const float Sig1 = FastTanh(Body1 * 1.3f) * Drive1 * HoodConduct;
                        OutL += Sig1 * PanL1;
                        OutR += Sig1 * PanR1;
                        D.PackerThudEnv[1] *= PackerDecay;
                        if (D.PackerThudEnv[1] < 1e-4f) D.PackerThudEnv[1] = 0.f;
                    }
                }
                if (bRunDamper)
                {
                    if (DamperGainL > 1e-4f) OutL += D.DamperValveBpL.Tick(Rng.NextSigned()) * DamperGainL;
                    if (DamperGainR > 1e-4f) OutR += D.DamperValveBpR.Tick(Rng.NextSigned()) * DamperGainR;
                }
                ImpBus.BufL[I] += OutL;
                ImpBus.BufR[I] += OutR;
            }
        }
    }

    // =========================================================================
    // BRAKES & ASSISTS BUS (Multi-Layer Cast-Iron GT3 / Carbon-Ceramic SU7 + ABS)
    // =========================================================================

    const bool bRunBite = (D.BrakeBiteGainL > TA::ActiveGainEpsilon || D.BrakeBiteGainR > TA::ActiveGainEpsilon);
    const bool bRunWhir = (D.BrakeWhirGainL > TA::ActiveGainEpsilon || D.BrakeWhirGainR > TA::ActiveGainEpsilon);
    const bool bRunLowGroan = (D.BrakeLowGroanEnvL > TA::ActiveGainEpsilon || D.BrakeLowGroanEnvR > TA::ActiveGainEpsilon);
    if (bRunBite || bRunWhir || bRunLowGroan)
    {
        const double BrkStep = double(FMath::Clamp(0.78f + 0.46f * SpeedNorm, 0.72f, 1.38f)) * double(RateScale);
        const float BiteGL = D.BrakeBiteGainL * BA::BiteScale;
        const float BiteGR = D.BrakeBiteGainR * BA::BiteScale;
        const float GroanScale = bGT3 ? BA::GroanScaleGt3 : (BA::GroanScaleEv * 0.60f);
        const float CeramicSubTrim = bGT3 ? 0.f : 0.55f; // Carbon-ceramic disc is stiffer/lighter with tighter <250 Hz high-speed rumble
        const float GroanGL = D.BrakeGroanGainL * GroanScale;
        const float GroanGR = D.BrakeGroanGainR * GroanScale;
        const float GroanLpCoef = ComputeOnePoleLpCoef(Rate, BA::GroanLpHz);

        // Audio 1.2 Pillar 2: Cast-iron vs carbon-ceramic 75-220 Hz low-speed stick-slip brake groan.
        const float LowGroanGL = D.BrakeLowGroanEnvL * BrkMat.LowGroanGain * FMath::Lerp(1.f, 1.28f, HoodPersp);
        const float LowGroanGR = D.BrakeLowGroanEnvR * BrkMat.LowGroanGain * FMath::Lerp(1.f, 1.28f, HoodPersp);
        const float GroanStickCoef = ComputeOnePoleLpCoef(Rate, BrkMat.LowGroanStickHz);
        if (bRunLowGroan)
        {
            const float SpeedPitch = 0.86f + 0.28f * FMath::Clamp(SpeedKph / 45.f, 0.f, 1.f);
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

        const float FallbackRevHz = SpeedMps / (2.f * UE_PI * BA::DefaultDiscRadiusM);
        const float WheelRevHzL = (WhirWheelRevHzDen[0] > 1e-4f) ? (WhirWheelRevHzNum[0] / WhirWheelRevHzDen[0]) : FallbackRevHz;
        const float WheelRevHzR = (WhirWheelRevHzDen[1] > 1e-4f) ? (WhirWheelRevHzNum[1] / WhirWheelRevHzDen[1]) : FallbackRevHz;
        const float SlotHzL = FMath::Clamp(BA::SlottedDiscSlotsPerRev * WheelRevHzL, 70.f, 1250.f);
        const float SlotHzR = FMath::Clamp(BA::SlottedDiscSlotsPerRev * WheelRevHzR * 1.014f, 70.f, 1250.f);
        const float WhirQ = bGT3 ? BA::WhirQGt3 : BA::WhirQEv;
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
        const float WhirScale = bGT3 ? BA::WhirScaleGt3 : BA::WhirScaleEv;
        const float WhirGL = D.BrakeWhirGainL * WhirScale;
        const float WhirGR = D.BrakeWhirGainR * WhirScale;

        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f, Tmp = 0.f;
            float BL = 0.f, BR = 0.f;
            if (BiteGL > TA::ActiveSampleEpsilon || GroanGL > TA::ActiveSampleEpsilon || WhirGL > TA::ActiveSampleEpsilon || LowGroanGL > TA::ActiveSampleEpsilon)
            {
                SampleLoopCubic(Bank->TrackBrakeBite, D.BrakeBitePosL, BrkStep, BL, Tmp);
                D.DiscGroanLpL += GroanLpCoef * (BL - D.DiscGroanLpL);
                SideL += (BL - CeramicSubTrim * D.DiscGroanLpL) * BiteGL + D.DiscGroanLpL * GroanGL;
            }
            if (BiteGR > TA::ActiveSampleEpsilon || GroanGR > TA::ActiveSampleEpsilon || WhirGR > TA::ActiveSampleEpsilon || LowGroanGR > TA::ActiveSampleEpsilon)
            {
                SampleLoopCubic(Bank->TrackBrakeBite, D.BrakeBitePosR, BrkStep * 1.011, Tmp, BR);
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
                SideL += FastTanh(GrL * 1.35f) * StickMod * LowGroanGL;
            }
            if (LowGroanGR > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.BrakeGroanStickLpR += GroanStickCoef * (Nz - D.BrakeGroanStickLpR);
                const float StickMod = 0.68f + 0.42f * FMath::Clamp(D.BrakeGroanStickLpR * 3.8f, -0.75f, 1.f);
                const float ExcR = BR * 1.15f + Nz * 0.65f;
                const float GrR = 0.80f * D.BrakeLowGroanBp0R.Tick(ExcR) + 0.55f * D.BrakeLowGroanBp1R.Tick(ExcR);
                SideR += FastTanh(GrR * 1.35f) * StickMod * LowGroanGR;
            }
            if (WhirGL > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.DiscWhirJitterLpL += WhirJitterCoef * (Nz - D.DiscWhirJitterLpL);
                const float JitL = FMath::Clamp(D.DiscWhirJitterLpL * 3.6f, -1.f, 1.f);
                // Stochastic FM micro-jitter on slot-passing chop removes pure-sine periodicity with zero L/R beat!
                D.DiscWhirPhaseL += WhirStepL * (1.f + 0.022f * BrkMat.WhirJitterDepth * JitL);
                if (D.DiscWhirPhaseL >= 1.f) D.DiscWhirPhaseL -= 1.f;
                const float AirChop = (1.f - BrkMat.WhirSineDepth)
                    + BrkMat.WhirSineDepth * FMath::Sin(2.f * UE_PI * D.DiscWhirPhaseL);
                SideL += D.DiscWhirBpL.Tick((0.65f * BL + 0.55f * Nz) * AirChop) * (WhirGL * 1.28f);
            }
            if (WhirGR > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.DiscWhirJitterLpR += WhirJitterCoef * (Nz - D.DiscWhirJitterLpR);
                const float JitR = FMath::Clamp(D.DiscWhirJitterLpR * 3.6f, -1.f, 1.f);
                D.DiscWhirPhaseR += WhirStepR * (1.f + 0.022f * BrkMat.WhirJitterDepth * JitR);
                if (D.DiscWhirPhaseR >= 1.f) D.DiscWhirPhaseR -= 1.f;
                const float AirChop = (1.f - BrkMat.WhirSineDepth)
                    + BrkMat.WhirSineDepth * FMath::Sin(2.f * UE_PI * D.DiscWhirPhaseR);
                SideR += D.DiscWhirBpR.Tick((0.65f * BR + 0.55f * Nz) * AirChop) * (WhirGR * 1.28f);
            }
            BrakeBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            BrakeBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }

    // Layer 2: Cast-Iron / Carbon-Ceramic Racing Brake Squeal (2.8-7.5 kHz organic resonant friction noise + micro-wander)
    if (D.BrakeSquealGainL > TA::ActiveGainEpsilon || D.BrakeSquealGainR > TA::ActiveGainEpsilon)
    {
        const float TempL = (BrakeTempDen[0] > 1e-4f) ? (BrakeTempNum[0] / BrakeTempDen[0]) : 280.f;
        const float TempR = (BrakeTempDen[1] > 1e-4f) ? (BrakeTempNum[1] / BrakeTempDen[1]) : 280.f;
        const float WanderCoef = ComputeRateEnvCoef(SubDt, 4.5f);
        D.BrkSqWanderL += WanderCoef * (Rng.NextSigned() - D.BrkSqWanderL);
        D.BrkSqWanderR += WanderCoef * (Rng.NextSigned() - D.BrkSqWanderR);

        const float OverheatShiftL = BrkMat.SquealOverheatPitch * FMath::SmoothStep(BrkMat.SquealOverheatStartC, BrkMat.SquealOverheatFullC, TempL);
        const float OverheatShiftR = BrkMat.SquealOverheatPitch * FMath::SmoothStep(BrkMat.SquealOverheatStartC, BrkMat.SquealOverheatFullC, TempR);
        const float PitchDriftL = 1.f + FMath::Clamp((TempL - 280.f) * 0.00025f, -0.05f, 0.07f)
            + OverheatShiftL + 0.04f * SpeedNorm + 0.022f * D.BrkSqWanderL;
        const float PitchDriftR = 1.f + FMath::Clamp((TempR - 280.f) * 0.00025f, -0.05f, 0.07f)
            + OverheatShiftR + 0.04f * SpeedNorm + 0.022f * D.BrkSqWanderR;

        const float HzL0 = FMath::Clamp(BrkMat.SquealBaseHzL0 * PitchDriftL, 2600.f, 4700.f);
        const float HzL1 = FMath::Clamp(BrkMat.SquealBaseHzL1 * PitchDriftL, 3800.f, 6900.f);
        const float HzR0 = FMath::Clamp(BrkMat.SquealBaseHzR0 * PitchDriftR, 2600.f, 4750.f);
        const float HzR1 = FMath::Clamp(BrkMat.SquealBaseHzR1 * PitchDriftR, 3800.f, 6900.f);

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

        const float AspLpCoef = ComputeOnePoleLpCoef(Rate, 12.f + 8.f * SpeedNorm);
        const float SqGL = D.BrakeSquealGainL * BA::SquealMasterGain;
        const float SqGR = D.BrakeSquealGainR * BA::SquealMasterGain;

        for (int32 I = 0; I < Count; ++I)
        {
            float OutL = 0.f, OutR = 0.f;
            if (SqGL > 0.0003f)
            {
                const float Nz = Rng.NextSigned();
                D.BrkSqAsperityLpL += AspLpCoef * (Nz - D.BrkSqAsperityLpL);
                const float Asp = 0.72f + 0.28f * FMath::Clamp(D.BrkSqAsperityLpL * 3.5f, -1.f, 1.f);
                const float S = 0.68f * D.BrkSqBp0L.Tick(Nz) + 0.44f * D.BrkSqBp1L.Tick(Nz);
                OutL = FastTanh(S * 1.4f) * Asp * SqGL;
            }
            if (SqGR > 0.0003f)
            {
                const float Nz = Rng.NextSigned();
                D.BrkSqAsperityLpR += AspLpCoef * (Nz - D.BrkSqAsperityLpR);
                const float Asp = 0.72f + 0.28f * FMath::Clamp(D.BrkSqAsperityLpR * 3.5f, -1.f, 1.f);
                const float S = 0.68f * D.BrkSqBp0R.Tick(Nz) + 0.44f * D.BrkSqBp1R.Tick(Nz);
                OutR = FastTanh(S * 1.4f) * Asp * SqGR;
            }
            BrakeBus.BufL[I] += OutL * TA::SidePanMain + OutR * TA::SidePanCross;
            BrakeBus.BufR[I] += OutR * TA::SidePanMain + OutL * TA::SidePanCross;
        }
    }

    // Layer 4: Authentic, Non-Boomy, High-Passed ABS Hydraulic Feedback (8-16 Hz)
    D.AbsDwellTimerL = FMath::Max(0.f, D.AbsDwellTimerL - SubDt);
    D.AbsDwellTimerR = FMath::Max(0.f, D.AbsDwellTimerR - SubDt);
    if (bAbsSideActive[0] || bAbsSideActive[1] || D.AbsTickEnvL > 0.001f || D.AbsTickEnvR > 0.001f
        || D.AbsModEnvL > 0.001f || D.AbsModEnvR > 0.001f)
    {
        const float AbsHzL = (8.f + 8.f * AbsSideDuty[0]) * D.AbsPeriodScaleL;
        const float AbsHzR = (8.f + 8.f * AbsSideDuty[1]) * D.AbsPeriodScaleR;
        const float CycleStepL = AbsHzL * Dt;
        const float CycleStepR = AbsHzR * Dt;
        const float TickDecay = FMath::Exp(-Dt / (bGT3 ? BA::AbsTickDecayGt3Sec : BA::AbsTickDecayEvSec));
        const float ModDecay  = FMath::Exp(-Dt / (bGT3 ? BA::AbsModDecayGt3Sec : BA::AbsModDecayEvSec));
        const float AbsHpCoef = ComputeOnePoleLpCoef(Rate, bGT3 ? BA::AbsHpGt3Hz : BA::AbsHpEvHz);

        const float TickGain = bGT3 ? BA::AbsTickGainGt3 : BA::AbsTickGainEv;
        const float LinkGain = bGT3 ? BA::AbsLinkGainGt3 : 0.f;
        const float ModDepth = bGT3 ? BA::AbsModDepthGt3 : BA::AbsModDepthEv;
        const float ModFloor = 1.f - ModDepth;
        const float JitterSpan = bGT3 ? 0.06f : 0.28f;
        const float DutyEnvL = FMath::SmoothStep(0.05f, 0.45f, AbsSideDuty[0]);
        const float DutyEnvR = FMath::SmoothStep(0.05f, 0.45f, AbsSideDuty[1]);

        if (bGT3 && bAbsSideActive[0] && bAbsSideActive[1] && FMath::Abs(AbsSideDuty[0] - AbsSideDuty[1]) < 0.08f)
        {
            const float TargetR = FMath::Fmod(D.AbsCyclePhaseL + 0.07f, 1.f);
            float Diff = TargetR - D.AbsCyclePhaseR;
            if (Diff > 0.5f) Diff -= 1.f;
            else if (Diff < -0.5f) Diff += 1.f;
            D.AbsCyclePhaseR = FMath::Fmod(D.AbsCyclePhaseR + Diff * 0.25f + 1.f, 1.f);
        }

        if (bAbsValveEdge[0] && D.AbsDwellTimerL <= 0.f && DutyEnvL > 0.001f)
        {
            D.AbsTickEnvL = DutyEnvL;
            D.AbsModEnvL = DutyEnvL;
            D.AbsCyclePhaseL = 0.f;
            D.AbsDwellTimerL = BA::AbsDwellSec;
            D.AbsPeriodScaleL = 1.f + JitterSpan * (Rng.NextUnit() - 0.5f);
        }
        if (bAbsValveEdge[1] && D.AbsDwellTimerR <= 0.f && DutyEnvR > 0.001f)
        {
            D.AbsTickEnvR = DutyEnvR;
            D.AbsModEnvR = DutyEnvR;
            D.AbsCyclePhaseR = bGT3 ? 0.07f : 0.37f;
            D.AbsDwellTimerR = BA::AbsDwellSec;
            D.AbsPeriodScaleR = 1.f + JitterSpan * (Rng.NextUnit() - 0.5f);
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
                    const float Amp = DutyEnvL * (0.90f + 0.20f * Rng.NextUnit());
                    D.AbsTickEnvL = Amp;
                    D.AbsModEnvL = Amp;
                    D.AbsDwellTimerL = BA::AbsDwellSec;
                    D.AbsPeriodScaleL = 1.f + JitterSpan * (Rng.NextUnit() - 0.5f);
                }
            }
            if (bAbsSideActive[1])
            {
                D.AbsCyclePhaseR += CycleStepR;
                if (D.AbsCyclePhaseR >= 1.f)
                {
                    D.AbsCyclePhaseR -= 1.f;
                    const float Amp = DutyEnvR * (0.90f + 0.20f * Rng.NextUnit());
                    D.AbsTickEnvR = Amp;
                    D.AbsModEnvR = Amp;
                    D.AbsDwellTimerR = BA::AbsDwellSec;
                    D.AbsPeriodScaleR = 1.f + JitterSpan * (Rng.NextUnit() - 0.5f);
                }
            }

            const float PressureModL = bAbsSideActive[0] ? (ModFloor + ModDepth * D.AbsModEnvL) : 1.f;
            const float PressureModR = bAbsSideActive[1] ? (ModFloor + ModDepth * D.AbsModEnvR) : 1.f;
            BrakeBus.BufL[I] *= PressureModL;
            BrakeBus.BufR[I] *= PressureModR;

            if (D.AbsTickEnvL > TA::ActiveSampleEpsilon || D.AbsModEnvL > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                float Raw = D.AbsTickBpL.Tick(Nz) * D.AbsTickEnvL * TickGain;
                if (LinkGain > 0.f)
                    Raw += D.AbsLinkBpL.Tick(Nz) * D.AbsTickEnvL * LinkGain;
                D.AbsHpLpL += AbsHpCoef * (Raw - D.AbsHpLpL);
                SideL = Raw - D.AbsHpLpL;
                D.AbsTickEnvL *= TickDecay;
                D.AbsModEnvL *= ModDecay;
            }
            if (D.AbsTickEnvR > TA::ActiveSampleEpsilon || D.AbsModEnvR > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                float Raw = D.AbsTickBpR.Tick(Nz) * D.AbsTickEnvR * TickGain;
                if (LinkGain > 0.f)
                    Raw += D.AbsLinkBpR.Tick(Nz) * D.AbsTickEnvR * LinkGain;
                D.AbsHpLpR += AbsHpCoef * (Raw - D.AbsHpLpR);
                SideR = Raw - D.AbsHpLpR;
                D.AbsTickEnvR *= TickDecay;
                D.AbsModEnvR *= ModDecay;
            }
            BrakeBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            BrakeBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }
}

void FVoice::RenderAeroWindSubBlock(int32 Count)
{
    namespace TA = TourAudio::TireAcoustics;
    namespace AA = TourAudio::AeroAcoustics;
    namespace DA = TourAudio::DynamicAeroAcoustics;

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
        AeroDsp.bFiltersInit = true;
    }

    const float SpeedKph = FMath::Clamp(State.SpeedKph, 0.f, TA::MaxClampedSpeedKph);
    const float V = FMath::Clamp(SpeedKph / TA::RefMaxSpeedKph, 0.f, 1.2f);
    const float SubDt = Dt * float(Count);
    const float HoodAmt = Unit(State.Hood);

    // Layer D (Standstill Grid Natural Track Air Floor): ~ -50 dBFS natural outdoor air contour at standstill,
    // smoothly yielding to exact 0.0 above 42 km/h as laminar airflow takes over (0 overhead at racing speed!).
    const float GridFade = 1.f - FMath::SmoothStep(DA::GridAirFadeStartKph, DA::GridAirFadeEndKph, SpeedKph);
    if (GridFade > 0.001f)
    {
        const float GridLpCoef = ComputeOnePoleLpCoef(Rate, DA::GridAirLpHz);
        const float GridGain = DA::GridAirGain * GridFade * FMath::Lerp(1.f, 0.65f, HoodAmt);
        for (int32 I = 0; I < Count; ++I)
        {
            AeroDsp.GridAirLpL += GridLpCoef * (Rng.NextSigned() - AeroDsp.GridAirLpL);
            AeroDsp.GridAirLpR += GridLpCoef * (Rng.NextSigned() - AeroDsp.GridAirLpR);
            WindBus.BufL[I] += AeroDsp.GridAirLpL * GridGain;
            WindBus.BufR[I] += AeroDsp.GridAirLpR * GridGain;
        }
    }

    if (V < AA::MinSpeedNorm) return;

    const bool bGT3 = IsGt3IceProfile(State.Profile);
    const float RateScale = TA::NominalSampleRateHz / Rate;

    // Smooth slipstream AeroDraft & crosswind AeroYawRad once per sub-block + detect knife-edge slipstream pull-out!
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

    const float TargetYaw = FMath::Clamp(FMath::IsFinite(State.AeroYawRad) ? State.AeroYawRad : 0.f, -1.2f, 1.2f);
    AeroDsp.YawSmooth += DraftCoef * (TargetYaw - AeroDsp.YawSmooth);
    if (FMath::Abs(AeroDsp.YawSmooth) < 1e-4f && FMath::Abs(TargetYaw) < 1e-4f) AeroDsp.YawSmooth = 0.f;

    // Layer A: Laminar wind pressure (q proportional to v^2) drops cleanly inside slipstream (-48% at Draft=1)
    // and rebounds sharply when pulling out into clean high-pressure air!
    const float Draft = AeroDsp.DraftSmooth;
    const float LaminarDrop = 1.f - DA::DraftLaminarReduction * Draft;
    const float PullOutBoost = 1.f + DA::PullOutReboundGain * AeroDsp.PullOutEnv;
    const double WindStep = double(FMath::Clamp(0.72f + 0.65f * V, 0.70f, 1.50f)) * double(RateScale);
    const float BaseGain = AA::WindBaseGain * V * (0.55f + 0.85f * V)
        * (1.f + AA::WindHoodBoost * HoodAmt) * LaminarDrop * PullOutBoost;

    const float GustLpCoef = ComputeOnePoleLpCoef(Rate, AA::WindGustLpHz);
    const float AirSheenGain = FMath::SmoothStep(AA::AirSheenMinKph, AA::AirSheenFullKph, SpeedKph)
        * (bGT3 ? AA::AirSheenGainGt3 : AA::AirSheenGainEv)
        * FMath::Lerp(1.f + DA::ChaseOpenSheenGain, 0.72f, HoodAmt) * LaminarDrop * PullOutBoost;
    const float AirHpCoef = ComputeOnePoleLpCoef(Rate, AA::AirSheenHpHz);

    // Layer B: Slipstream dirty-air buffeting (12-48 Hz asymmetric pressure pulses + 140-420 Hz wake vortex).
    // Strictly 0 cycles when AeroDraft < 0.01!
    const bool bRunDirtyAir = (Draft > DA::DraftBypassEpsilon);
    const float DynPress = FMath::Clamp(V * V, 0.f, 1.4f);
    const float BuffetLpCoef = bRunDirtyAir ? ComputeOnePoleLpCoef(Rate, DA::BuffetLpHz) : 0.f;
    const float VortexLpCoef = bRunDirtyAir ? ComputeOnePoleLpCoef(Rate, 460.f) : 0.f;
    const float BuffetGain = bRunDirtyAir ? (Draft * DynPress * DA::BuffetGain * FMath::Lerp(0.85f, 1.15f, HoodAmt)) : 0.f;
    const float VortexGain = bRunDirtyAir ? (Draft * DynPress * DA::DirtyVortexGain * 1.45f) : 0.f;

    // Layer C: Crosswind yaw shear (A-pillar / mirror 600-2400 Hz asymmetric windward bias).
    // Strictly 0 cycles when |AeroYawRad| < 0.018 rad!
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
        const float YawTotal = YawNorm * FMath::Clamp(V * 1.1f, 0.f, 1.3f) * DA::YawShearGain;
        YawGainL = YawTotal * (1.f - DA::YawWindwardPanBias * YawSign);
        YawGainR = YawTotal * (1.f + DA::YawWindwardPanBias * YawSign);
    }

    // Layer D: Perspective physical split — Hood enclosed cabin pressure boom (110-380 Hz) + 3.4 kHz windshield LPF
    // vs Chase open rear-wing/diffuser airflow hiss (1.35+ kHz).
    const bool bRunHoodWind = (HoodAmt > 0.01f);
    const float CabinLpCoef = bRunHoodWind ? ComputeOnePoleLpCoef(Rate, DA::CabinWindLpHz) : 0.f;
    const float CabinBoomGain = bRunHoodWind ? (HoodAmt * DA::CabinBoomGain * BaseGain) : 0.f;
    const float CabinLpMix = HoodAmt * DA::CabinWindLpBlend;
    const float ChaseOpenCoef = (!bRunHoodWind || HoodAmt < 0.99f) ? ComputeOnePoleLpCoef(Rate, DA::ChaseOpenHpHz) : 0.f;
    const float ChaseOpenMix = (1.f - HoodAmt) * DA::ChaseOpenSheenGain;

    for (int32 I = 0; I < Count; ++I)
    {
        float WL = 0.f, WR = 0.f;
        SampleLoopCubic(Bank->TrackAeroWind, WindPos, WindStep, WL, WR);

        const float GustNz = Rng.NextSigned();
        GustLp1 += GustLpCoef * (GustNz - GustLp1);
        GustLp2 += GustLpCoef * (GustLp1 - GustLp2);
        const float Gust = 1.f + FMath::Clamp(GustLp2 * 4.5f, -AA::WindGustDepth, AA::WindGustDepth);
        const float G = BaseGain * Gust;

        float OutL = WL * G;
        float OutR = WR * G;

        // Layer D perspective shaping on Layer A laminar flow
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

        // Layer B: Slipstream dirty-air asymmetric low-frequency buffeting (12-48 Hz) + wake vortex (140-420 Hz)
        // 2-pole 460 Hz LPF cascade after DirtyVortexBp guarantees -18 dB/oct rolloff -> zero >1.2 kHz bleed!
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

        // Layer C: Crosswind yaw shear (600-2400 Hz asymmetric windward A-pillar/mirror whistle)
        if (bRunYawShear)
        {
            const float NL = Rng.NextSigned();
            const float NR = Rng.NextSigned();
            OutL += AeroDsp.YawShearBpL.Tick(NL) * YawGainL;
            OutR += AeroDsp.YawShearBpR.Tick(NR) * YawGainR;
        }

        WindBus.BufL[I] += OutL;
        WindBus.BufR[I] += OutR;
    }
}
}
