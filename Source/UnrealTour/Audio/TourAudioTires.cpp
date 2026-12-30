#include "TourSound.h"
#include "TourAudioTireProfile.h"
#include "TourAudioChassisProfile.h"

namespace TourAudio
{
static FORCEINLINE float SafeFiniteTire(float V, float Fallback)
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
    namespace TS = TourAudio::TireSynthTuning;
    const FRoad& Road = State.Road;
    const float Speed = FMath::Clamp(State.SpeedKph / TA::RefMaxSpeedKph, 0.f, 1.2f);
    const float Moving = Unit(State.SpeedKph * TA::MovingGateKphScale);
    if (Moving <= TA::ActiveGainEpsilon) return;

    const float Roll = Moving * (TS::RollCurveBase + TS::RollCurveSpan * FMath::Sqrt(FMath::Max(Speed, 0.f)));
    const float Hard = FMath::Max(Road.Contact - Road.Turf, 0.f);
    const float RateScale = TA::NominalSampleRateHz / Rate;

    FAudioBusStrip& TireBus = Mixer.Bus(EAudioBus::TiresAndSurface);
    FAudioBusStrip& BrakeBus = Mixer.Bus(EAudioBus::BrakesAndAssists);

    if (Hard > TA::ActiveGainEpsilon)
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

    if (Road.Scrub > TS::LoadMinRatio)
    {
        const float ScrubAmt = FMath::SmoothStep(TA::MarblesMinDebris, TS::WetSprayPinkMix, Road.Scrub);
        const float SquealAmt = FMath::SmoothStep(TS::ChatterGrainWeight, 0.95f, Road.Scrub);
        const double ScStep = double(FMath::Clamp(TS::ScrubStepBase + TS::ScrubStepVelSlope * Speed + 0.18f * Road.Scrub, TS::ScrubStepMin, TA::RollStepMax)) * double(RateScale);
        const double SqStep = double(FMath::Clamp(TS::SquealStepBase + TS::SquealStepVelSlope * Speed + 0.22f * Road.Scrub, TS::ScrubStepBase, 1.48f)) * double(RateScale);
        const float ScGain = Moving * ScrubAmt * TS::LegacyScrubGain;
        const float SqGain = Moving * SquealAmt * TS::LegacySquealGain;
        const bool bPlaySqueal = (SquealAmt > TA::ActiveGainEpsilon);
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

    if (Road.Kerb > TA::ActiveGainEpsilon)
    {
        const double KerbStep = double(FMath::Clamp(State.SpeedKph / TS::LegacyKerbDivKph, TA::KerbStepMin, TA::KerbStepMax)) * double(RateScale);
        const float G = Moving * Road.Kerb * (TS::LegacyKerbBase + TS::LegacyKerbSpan * Speed) * TA::KerbRibGain;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackKerbRumble, KerbPos, KerbStep, L, R);
            TireBus.BufL[I] += L * G;
            TireBus.BufR[I] += R * G;
        }
    }

    const float TurfSpeed = FMath::SmoothStep(TS::LegacyGrassMinKph, TS::LegacyGrassFullKph, State.SpeedKph);
    if (Road.Turf > TA::ActiveGainEpsilon && TurfSpeed > TA::ActiveGainEpsilon)
    {
        const double TurfStep = double(FMath::Clamp(TS::GrassStepBase + TS::GrassStepSlope * Speed, TS::GrassStepMin, TS::GrassStepMax)) * double(RateScale);
        const float SlipMod = 1.f + TS::PackerPanSpread * Unit(Road.TurfSlip);
        const float G = TurfSpeed * (TS::LegacyGrassBase + TS::LegacyGrassSpan * FMath::Sqrt(FMath::Max(Speed, 0.f))) * Road.Turf * SlipMod * TA::GrassBedGain;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackGrassTurf, GrassPos, TurfStep, L, R);
            TireBus.BufL[I] += L * G;
            TireBus.BufR[I] += R * G;
        }
    }

    const float LooseSpeed = FMath::SmoothStep(TS::LegacyGravelMinKph, TS::LegacyGravelFullKph, State.SpeedKph);
    if (Road.Loose > TA::ActiveGainEpsilon && LooseSpeed > TA::ActiveGainEpsilon)
    {
        const double GrStep = double(FMath::Clamp(TS::GravelStepBase + TS::GravelStepSlope * Speed, TS::GravelStepMin, TS::GravelStepMax)) * double(RateScale);
        const float G = LooseSpeed * (TS::LegacyGravelBase + TS::LegacyGravelSpan * FMath::Sqrt(FMath::Max(Speed, 0.f))) * Road.Loose * TA::GravelBedGain;
        for (int32 I = 0; I < Count; ++I)
        {
            float L = 0.f, R = 0.f;
            SampleLoopCubic(Bank->TrackGravelLoose, GravelPos, GrStep, L, R);
            TireBus.BufL[I] += L * G;
            TireBus.BufR[I] += R * G;
        }
    }

    if (Road.BrakeLoad > 0.005f)
    {
        const double BrkStep = double(FMath::Clamp(TS::BrakeStepBase + TS::BrakeStepSlope * Speed, TS::BrakeStepMin, TS::BrakeStepMax)) * double(RateScale);
        const float G = Roll * Road.BrakeLoad * (TS::BrightBase + TS::WetSquealDampCoeff * Speed) * TS::LegacyBrakeGainScale;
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
    namespace TS = TourAudio::TireSynthTuning;
    namespace BA = TourAudio::BrakeAcoustics;
    namespace SA = TourAudio::SuspensionAcoustics;
    namespace DAA = TourAudio::DamageAeroAcoustics;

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
        D.PuddleWhooshBpL.Tune(Rate, TA::PuddleWhooshHzL, TS::PuddleWhooshQ);
        D.PuddleWhooshBpR.Tune(Rate, TA::PuddleWhooshHzR, TS::PuddleWhooshQ);
        D.PuddleSplashBpL.Tune(Rate, TA::PuddleSplashHzL, TS::PuddleSplashQ);
        D.PuddleSplashBpR.Tune(Rate, TA::PuddleSplashHzR, TS::PuddleSplashQ);
        D.WetGrooveBpL.Tune(Rate, TS::WetGrooveInitHzL, TA::WetGrooveQ);
        D.WetGrooveBpR.Tune(Rate, TS::WetGrooveInitHzR, TA::WetGrooveQ);
        D.AquaplaneWashBpL.Tune(Rate, TA::AquaplaneWashHzL, TA::AquaplaneWashQ);
        D.AquaplaneWashBpR.Tune(Rate, TA::AquaplaneWashHzR, TA::AquaplaneWashQ);

        for (int32 S = 0; S < 2; ++S)
        {
            const float SideDetune = (S == 0) ? 1.0f : TS::SideDetuneKerb;
            D.AxleKerbChassisBp[0][S].Tune(Rate, TA::KerbFrontChassisHz * SideDetune, TA::KerbChassisQ);
            D.AxleKerbChassisBp[1][S].Tune(Rate, TA::KerbRearChassisHz * SideDetune, TA::KerbChassisQ);
            D.KerbSidewallBp[0][S].Tune(Rate, 220.f * SideDetune, 2.2f);
            D.KerbSidewallBp[1][S].Tune(Rate, 195.f * SideDetune, 2.1f);
            D.FlatSpotBp[S].Tune(Rate, (S == 0 ? 80.f : 86.f), 2.4f);
            D.RearPuddleFloorBp[S].Tune(Rate, (S == 0 ? 255.f : 272.f), 1.45f);
            D.AxleCarcassBp[0][S].Tune(Rate, TS::CarcassFrontInitHz * SideDetune, TA::CarcassFrontQ);
            D.AxleCarcassBp[1][S].Tune(Rate, TS::CarcassRearInitHz * SideDetune, TA::CarcassRearQ);
            D.AxleChatterBp0[0][S].Tune(Rate, TS::ChatterFrontInitHz0 * SideDetune, TA::ChatterFrontQ0);
            D.AxleChatterBp1[0][S].Tune(Rate, TS::ChatterFrontInitHz1 * SideDetune, TA::ChatterFrontQ1);
            D.AxleChatterBp0[1][S].Tune(Rate, TS::ChatterRearInitHz0 * SideDetune, TA::ChatterRearQ0);
            D.AxleChatterBp1[1][S].Tune(Rate, TS::ChatterRearInitHz1 * SideDetune, TA::ChatterRearQ1);
            D.SuspDmgHumBp[S].Tune(Rate, DAA::SuspHumHzBase * SideDetune, DAA::SuspHumQ);
            D.SuspRattleLowBp[S].Tune(Rate, DAA::SuspRattleLowHz * SideDetune, DAA::SuspRattleQ);
            D.SuspRattleHighBp[S].Tune(Rate, DAA::SuspRattleHighHz * SideDetune, DAA::SuspRattleQ);
        }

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

    const float SpeedKph = FMath::Clamp(SafeFiniteTire(State.SpeedKph, 0.f), 0.f, TA::MaxClampedSpeedKph);
    const float SpeedMps = SpeedKph * TA::KphToMps;
    const float SpeedNorm = FMath::Clamp(SpeedKph / TA::RefMaxSpeedKph, 0.f, 1.2f);
    const float Moving = Unit(SpeedKph * TA::MovingGateKphScale);
    const float MovingBrake = FMath::SmoothStep(BA::MinSpeedKph, BA::FullSpeedKph, SpeedKph);
    const float RateScale = TA::NominalSampleRateHz / Rate;
    const bool bGT3 = IsGt3IceProfile(State.Profile);

    const uint8 Compound = (W.CompoundKind <= 2u) ? W.CompoundKind : (bGT3 ? 0u : 1u);
    const FTireCompoundAcousticProfile Prof = GetTireCompoundAcousticProfile(Compound);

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
    float AxlePuddleDepthMm[2][2] = {};
    float AxleHardLoad[2][2] = {};
    float SideMaxAquaplane[2] = {0.f, 0.f};
    float SideHardLoad[2] = {0.f, 0.f};
    float FlatSpotWheelHz[NumWheels] = {};
    float FlatSpotWheelLoad[NumWheels] = {};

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

    // Physics 1.6 single-corner suspension damage accumulators (0-cost bypass when undamaged).
    float TargetSuspDmgHum[2] = {0.f, 0.f};
    float SuspDmgOmegaNum[2] = {0.f, 0.f}, SuspDmgOmegaDen[2] = {0.f, 0.f};

    FBrakeSubBlockTargets BrakeTargets;
    BrakeTargets.SpeedKph = SpeedKph;
    BrakeTargets.SpeedMps = SpeedMps;
    BrakeTargets.SpeedNorm = SpeedNorm;
    BrakeTargets.SubDt = SubDt;
    BrakeTargets.RateScale = RateScale;
    BrakeTargets.bGT3 = bGT3;
    BrakeTargets.BrakeDiscMaterial = W.BrakeDiscMaterial;

    const FBrakeMaterialAcousticProfile BrkMat = GetBrakeMaterialProfile(W.BrakeDiscMaterial, State.Profile);
    float AxlePackerSustain[2] = {0.f, 0.f};
    float AxlePackerPanNum[2] = {0.f, 0.f};
    float AxlePackerPanDen[2] = {0.f, 0.f};
    float SideDamperVel[2] = {0.f, 0.f};

    const float GlobalWet = Unit(SafeFiniteTire(W.Wetness, 0.f));
    const bool bAuthoritativeWet = (State.bPerWheelWetnessAuthoritative != 0u);
    const float SpeedSqRaw = SpeedNorm * SpeedNorm;
    const float WetSpeedSqCurve = SpeedSqRaw / (1.f + TS::WetSpeedCurveDenom * SpeedSqRaw);
    const float MaxBrkFrontNm = (W.MaxBrakeTorqueNm[0] > TS::MinValidMaxBrakeNm) ? W.MaxBrakeTorqueNm[0] : (bGT3 ? TS::DefaultMaxBrkFrontGt3Nm : TS::DefaultMaxBrkFrontEvNm);
    const float MaxBrkRearNm  = (W.MaxBrakeTorqueNm[1] > TS::MinValidMaxBrakeNm) ? W.MaxBrakeTorqueNm[1] : (bGT3 ? TS::DefaultMaxBrkRearGt3Nm : TS::DefaultMaxBrkRearEvNm);

    for (int32 I = 0; I < NumWheels; ++I)
    {
        const int32 Side = (I & 1);
        const int32 Axle = (I >> 1);
        const bool bFront = (Axle == 0);

        const float NomLoadN = (W.NominalLoadN[I] > 100.f) ? W.NominalLoadN[I] : (bGT3 ? TS::DefaultNomLoadGt3N : TS::DefaultNomLoadEvN);
        const float LoadN = FMath::Max(SafeFiniteTire(W.LoadN[I], 0.f), 0.f);
        const float LoadRatio = FMath::Clamp(LoadN / NomLoadN, 0.f, TS::LoadRatioMax);
        const float LoadW = (LoadRatio > TS::LoadMinRatio) ? (TS::LoadHalfWeight * FMath::Sqrt(LoadRatio)) : 0.f;
        const float CarcassLoadW = (LoadRatio > TS::LoadMinRatio) ? (TS::LoadHalfWeight * FMath::Pow(LoadRatio, TA::LoadPowerExponent)) : 0.f;

        const float RCorner = FMath::Clamp(SafeFiniteTire(W.WheelRadiusM[I], TA::DefaultWheelRadiusM), TA::MinWheelRadiusM, TA::MaxWheelRadiusM);
        const float RawRoadSpd = SafeFiniteTire(W.RoadSpeedMps[I], 0.f);
        const float WheelRoadSpeedMps = (FMath::Abs(RawRoadSpd) > 1e-4f) ? FMath::Abs(RawRoadSpd) : SpeedMps;
        const float WheelOmegaAbs = FMath::Abs(SafeFiniteTire(W.WheelOmegaRad[I], 0.f));
        const float VSlipLon = SafeFiniteTire(W.VSlipLonMps[I], 0.f);
        const float VSlipLat = SafeFiniteTire(W.VSlipLatMps[I], 0.f);
        const float BurnoutIn = Unit(SafeFiniteTire(W.BurnoutIntensity[I], 0.f));
        const float DriftIn   = Unit(SafeFiniteTire(W.DriftIntensity[I], 0.f));
        const float LockupIn  = Unit(SafeFiniteTire(W.LockupIntensity[I], 0.f));
        const float GravelDustIn = Unit(SafeFiniteTire(W.GravelDustIntensity[I], 0.f));
        const float SlipPowerW = FMath::Max(SafeFiniteTire(W.SlipPowerW[I], 0.f), 0.f);

        float VSlipTotal = FMath::Max(SafeFiniteTire(W.VSlipTotalMps[I], 0.f), FMath::Sqrt(VSlipLon * VSlipLon + VSlipLat * VSlipLat));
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
                VSlipTotal = TS::FallbackSlipBaseMps + TS::FallbackSlipSpanMps * MaxInt;
        }
        const float WheelTreadSpeedMps = (WheelOmegaAbs > 1e-4f)
            ? (WheelOmegaAbs * RCorner)
            : FMath::Max(0.f, WheelRoadSpeedMps + VSlipLon);
        const float EffGravelMotionMps = FMath::Max(WheelRoadSpeedMps, FMath::Max(WheelTreadSpeedMps, VSlipTotal));

        const float EffectiveMotionGate = bStandstillLocked ? 0.f : FMath::Max3(
            Moving,
            Unit(VSlipTotal * TA::SlipMotionVelScale),
            FMath::Max(GravelDustIn, FMath::SmoothStep(TA::GravelMinSpeedMps, TA::GravelFullSpeedMps, EffGravelMotionMps) * ((W.SurfaceKind[I] == 3 || W.SurfaceKind[I] == 4) ? 1.f : 0.f)));

        // ABS valve edge detection
        const float FricTq = FMath::Max(SafeFiniteTire(W.BrakeFrictionTorqueNm[I], 0.f), 0.f);
        const float WheelAbsDuty = Unit(SafeFiniteTire(W.BrakeAbsDuty[I], 0.f));
        const uint8 ValveNow = (W.BrakeAbsValveState[I] <= 2u) ? W.BrakeAbsValveState[I] : 0u;
        const bool bWheelAbsOn = (W.bBrakeAbsActive && (ValveNow != 0u || FricTq > 1.f))
            || (WheelAbsDuty > 0.08f && FricTq > 1.f && W.BrakePedal > 0.01f);
        bool bThisWheelAbsEdge = false;
        if (bWheelAbsOn && SpeedKph > BA::AbsMinSpeedKph)
        {
            BrakeTargets.bAbsSideActive[Side] = true;
            BrakeTargets.AbsSideDuty[Side] = FMath::Max(BrakeTargets.AbsSideDuty[Side], WheelAbsDuty);
            if ((ValveNow == 2u && D.PrevValveState[I] != 2u) || (ValveNow == 0u && D.PrevValveState[I] == 2u))
            {
                BrakeTargets.bAbsValveEdge[Side] = true;
                bThisWheelAbsEdge = true;
            }
        }
        D.PrevValveState[I] = ValveNow;

        const float BumpN = FMath::Max(SafeFiniteTire(W.BumpStopForceN[I], 0.f), 0.f);
        const float AbsVcomp = FMath::Abs(SafeFiniteTire(W.SuspVelMps[I], 0.f));

        // Audio 2.0 Wave 2.0-A: Physics 1.6 single-corner suspension damage (directional bearing rub hum + loose kerb/packer rattle).
        // Zero-cost bypass when DamageCornerSusp[I] <= 0.10!
        const float CornerDmg = Unit(SafeFiniteTire(State.DamageCornerSusp[I], 0.f));
        if (CornerDmg > DAA::SuspDamageOnset && LoadW > 0.f)
        {
            const float DmgNorm = FMath::SmoothStep(DAA::SuspDamageOnset, 1.f, CornerDmg);
            const float WheelOmegaEff = (WheelOmegaAbs > 0.5f) ? WheelOmegaAbs : (WheelRoadSpeedMps / RCorner);
            if (WheelOmegaEff > 2.f)
            {
                const float HumW = DmgNorm * FMath::SmoothStep(2.f, 22.f, WheelOmegaEff) * FMath::Min(LoadW * 1.6f, 1.2f);
                TargetSuspDmgHum[Side] += HumW;
                SuspDmgOmegaNum[Side] += WheelOmegaEff * HumW;
                SuspDmgOmegaDen[Side] += HumW;
            }
            const float KerbNow = Unit(SafeFiniteTire(W.KerbFraction[I], 0.f));
            if (AbsVcomp > DAA::SuspRattleVelOnsetMps || BumpN > DAA::SuspRattleBumpOnsetN || (KerbNow > 0.35f && Moving > 0.25f))
            {
                const float Excite = FMath::Max3(
                    FMath::SmoothStep(DAA::SuspRattleVelOnsetMps, 1.4f, AbsVcomp),
                    FMath::SmoothStep(DAA::SuspRattleBumpOnsetN, 2600.f, BumpN),
                    KerbNow * Moving * 0.72f);
                D.SuspRattleEnv[Side] = FMath::Max(D.SuspRattleEnv[Side], DmgNorm * Excite);
            }
        }

        if (LoadW > 0.f && EffectiveMotionGate > TA::ActiveGainEpsilon)
        {
            const int8 Surf = W.SurfaceKind[I];
            float KerbW = Unit(SafeFiniteTire(W.KerbFraction[I], 0.f));
            if (Surf == 2) KerbW = FMath::Max(KerbW, TS::SurfKerbMinWeight);
            const float HeightM = FMath::Clamp(SafeFiniteTire(W.HeightRangeM[I], 0.f), 0.f, 0.08f);
            const float KerbRelief = 1.f + TA::KerbHeightReliefScale * FMath::Min(HeightM, TA::KerbHeightMaxM);
            const bool bKerbImpactEdge = (KerbW > 0.25f && D.PrevWheelKerb[I] <= 0.15f);
            D.PrevWheelKerb[I] = KerbW;

            float GravelW = Unit(SafeFiniteTire(W.GravelFraction[I], 0.f));
            if (Surf == 4) GravelW = FMath::Max(GravelW, Unit(1.f - KerbW));
            float GrassW = Unit(SafeFiniteTire(W.GrassFraction[I], 0.f));
            if (Surf == 3) GrassW = FMath::Max(GrassW, Unit(1.f - KerbW - GravelW));
            if (Surf == 0 || Surf == 1 || Surf == 5 || Surf == 6)
            {
                GravelW = 0.f;
                if (GrassW < 0.01f || Surf == 5 || Surf == 6) GrassW = 0.f;
            }
            const float SoftW = Unit(GrassW + GravelW);
            const float HardW = Unit(1.f - SoftW);

            float WheelWet = Unit(SafeFiniteTire(W.WheelWetness[I], 0.f));
            if (!bAuthoritativeWet)
            {
                WheelWet = FMath::Max(GlobalWet, WheelWet);
                if (Surf == 1) WheelWet = FMath::Max(WheelWet, TS::SurfWetFallbackMin);
            }
            const float WheelDepthMm = FMath::Clamp(SafeFiniteTire(W.WheelWaterDepthMm[I], 0.f), 0.f, TS::MaxWaterDepthMm);
            const float WheelAquaplane = Unit(SafeFiniteTire(W.WheelAquaplaneRatio[I], 0.f));
            const float ContactGround = FMath::Clamp(1.f - TA::AquaplaneDryDropFactor * WheelAquaplane, TS::MinContactGround, 1.f);

            if (HardW > 0.01f)
            {
                SideMaxPuddleDepthMm[Side] = FMath::Max(SideMaxPuddleDepthMm[Side], WheelDepthMm);
                AxlePuddleDepthMm[Axle][Side] = WheelDepthMm;
                AxleHardLoad[Axle][Side] = LoadW * HardW;
                SideMaxAquaplane[Side] = FMath::Max(SideMaxAquaplane[Side], WheelAquaplane);
                SideHardLoad[Side] += LoadW * HardW;
            }
            BrakeTargets.SideWetness[Side] = FMath::Max(BrakeTargets.SideWetness[Side], WheelWet);

            const float SlipDeg = FMath::RadiansToDegrees(FMath::Abs(SafeFiniteTire(W.SlipAngleRad[I], 0.f)));
            const float AlphaPeak = FMath::Clamp(SafeFiniteTire(W.EffectiveAlphaPeakDeg[I], TA::DefaultAlphaPeakDeg), TA::MinAlphaPeakDeg, TA::MaxAlphaPeakDeg);
            const float AlphaNorm = SlipDeg / AlphaPeak;

            const float SignedKappa = FMath::Clamp(SafeFiniteTire(W.SlipRatio[I], 0.f), -1.5f, 1.5f);
            const float NegSlip = FMath::Max(-SignedKappa, 0.f);
            const float PosSlip = FMath::Max(SignedKappa, 0.f);
            const float KappaNorm = FMath::Abs(SignedKappa) / FMath::Max(Prof.KappaPeakRef, 0.05f);

            const float RoadLockGate = FMath::SmoothStep(TA::LockupMinRoadSpeedMps, TA::LockupFullRoadSpeedMps, WheelRoadSpeedMps);
            const float LegacyLockAmt = (W.bWheelLocked[I] != 0u)
                ? FMath::Max(0.95f, FMath::SmoothStep(TS::LockNegSlipLo, TS::LockNegSlipHiLocked, NegSlip))
                : FMath::SmoothStep(TS::LockNegSlipLo, TS::LockNegSlipHiFree, NegSlip);
            const float LockupAmt = FMath::Max(LockupIn, LegacyLockAmt) * RoadLockGate;

            // Audio 2.1 Pillar D: Post-lockup persistent wheel-synchronous flat-spot accumulation & rolling self-heal.
            if (LockupAmt > 0.35f && WheelRoadSpeedMps > 12.f && HardW > 0.25f)
            {
                D.FlatSpotSeverity[I] = FMath::Min(1.f, D.FlatSpotSeverity[I] + 0.35f * (LockupAmt - 0.35f) * SubDt);
            }
            else if (D.FlatSpotSeverity[I] > 0.f && LockupAmt < 0.10f && WheelRoadSpeedMps > 2.f)
            {
                D.FlatSpotSeverity[I] = FMath::Max(0.f, D.FlatSpotSeverity[I] - (WheelRoadSpeedMps * SubDt) / 1200.f);
            }
            if (D.FlatSpotSeverity[I] > 0.03f && WheelRoadSpeedMps > 5.f && LockupAmt < 0.55f)
            {
                const float RevHz = (WheelOmegaAbs > 1.f)
                    ? (WheelOmegaAbs / (2.f * UE_PI))
                    : (WheelRoadSpeedMps / (2.f * UE_PI * RCorner));
                FlatSpotWheelHz[I] = FMath::Clamp(RevHz, 1.f, 45.f);
                FlatSpotWheelLoad[I] = LoadW * HardW;
            }

            const float BurnoutVelProxy = (VSlipLon > TS::BurnoutSlipRefMps && HardW > 0.f)
                ? (FMath::SmoothStep(TS::BurnoutSlipRefMps, 14.0f, VSlipLon) * TS::SurfKerbMinWeight)
                : 0.f;
            const float BurnoutAmt = FMath::Max(BurnoutIn, BurnoutVelProxy);
            const float SpinAmt = (W.bWheelSpinning[I] != 0u)
                ? FMath::Max(TS::ScrubStepBase, FMath::SmoothStep(TS::SpinPosSlipLo, TS::SpinPosSlipHiSpin, PosSlip))
                : FMath::SmoothStep(TS::SpinPosSlipLo, TS::SpinPosSlipHiFree, PosSlip);

            const float LatPresence = FMath::SmoothStep(TS::LatPresenceLo, TS::LatPresenceHi, AlphaNorm);
            const float EffKappaForRho = (SignedKappa < 0.f && LockupAmt < 0.05f)
                ? (KappaNorm * FMath::Lerp(TA::PureLongitudinalPreLimitCap, 1.0f, LatPresence))
                : KappaNorm;
            const float RhoGeom = FMath::Sqrt(AlphaNorm * AlphaNorm + EffKappaForRho * EffKappaForRho);
            const float BridgedCombined = SafeFiniteTire(W.CombinedSlipNorm[I], -1.f);
            const float RhoEff = (BridgedCombined >= 0.f)
                ? FMath::Max(BridgedCombined * FMath::Lerp(TA::PureLongitudinalPreLimitCap, 1.0f, FMath::Max(LatPresence, FMath::Max(LockupAmt, PosSlip))), RhoGeom)
                : RhoGeom;

            const float TrailNorm = FMath::Clamp(SafeFiniteTire(W.PneumaticTrailNorm[I], 1.f), -0.25f, 1.f);
            const float TrailCollapse = (1.f - FMath::SmoothStep(TA::TrailCollapseLo, TA::TrailCollapseHi, TrailNorm))
                * FMath::SmoothStep(TA::TrailSlipGateLo, TA::TrailSlipGateHi, RhoEff);

            const float TIn   = SafeFiniteTire(W.TireTempInnerC[I], TS::DefaultTempC);
            const float TMid  = SafeFiniteTire(W.TireTempMidC[I], TS::DefaultTempC);
            const float TOut  = SafeFiniteTire(W.TireTempOuterC[I], TS::DefaultTempC);
            const float TFl   = SafeFiniteTire(W.TireFlashTempC[I], TS::DefaultTempC);
            const float TCarc = SafeFiniteTire(W.TireCarcassTempC[I], TS::DefaultTempC);
            const float Wear  = Unit(SafeFiniteTire(W.TireWear[I], 0.f));
            const float GrainIn = Unit(SafeFiniteTire(W.TireGrain[I], 0.f));

            const float SurfMeanC = (TIn + TMid + TOut) * (1.f / 3.f);
            const float EffTempC = 0.5f * SurfMeanC + 0.25f * TFl + 0.25f * TCarc;

            const float ColdFactor = 1.f - FMath::SmoothStep(Prof.ColdTempC, Prof.OptTempC - TS::ColdTempOffsetC, TS::SurfWetFallbackMin * SurfMeanC + TS::PackerPanSpread * TCarc);
            const float HotFactor  = FMath::SmoothStep(Prof.OptTempC + TS::HotTempOffsetC, Prof.HotTempC, EffTempC);
            const float CookedFactor = Unit(HotFactor + TS::CookedWearScale * FMath::SmoothStep(TS::CookedWearLo, TS::CookedWearHi, Wear));
            const float GrainFactor  = Unit(FMath::Max(GrainIn, TS::LegacyScrubGain * ColdFactor * FMath::SmoothStep(TS::WetSprayPinkMix, 1.0f, RhoEff)));

            const float TempPitchMul = 1.f + FMath::Clamp((Prof.OptTempC - EffTempC) * TS::TempPitchCoeff, TS::TempPitchMin, TS::TempPitchMax) - TS::WearPitchDrop * Wear;
            const float LoadPitchMul = 1.f - TS::LoadPitchCoeff * FMath::Clamp(LoadRatio - 1.f, -TS::GrassStepBase, TS::SquealDriveScale);
            const float AxlePitchMul = bFront ? TS::FrontAxlePitchMul : TS::RearAxlePitchMul;
            const float WetSquealDamp = (1.f - TS::WetSquealDampCoeff * WheelWet) * ContactGround;
            const float WetPitchMul = 1.f + TS::WetPitchRiseCoeff * WheelWet;
            const float WheelPitch = Prof.PitchMul * TempPitchMul * LoadPitchMul * AxlePitchMul * WetPitchMul;

            float Layer1Drive = FMath::SmoothStep(TA::Layer1OnsetRho, TA::Layer1FullRho, RhoEff);
            float Layer2Drive = FMath::SmoothStep(TA::Layer2OnsetRho, TA::Layer2FullRho, RhoEff + 0.16f * TrailCollapse);
            float Layer3Drive = FMath::SmoothStep(TA::Layer3OnsetRho, TA::Layer3FullRho, RhoEff);
            if (DriftIn > TA::ActiveGainEpsilon)
            {
                const float LatVelMod = (FMath::Abs(VSlipLat) > 0.1f)
                    ? (TS::SurfWetFallbackMin + TS::PackerPanSpread * FMath::SmoothStep(TA::LockupMinRoadSpeedMps, 8.5f, FMath::Abs(VSlipLat)))
                    : 1.f;
                Layer1Drive = FMath::Max(Layer1Drive, FMath::SmoothStep(0.05f, TS::PackerPanSpread, DriftIn) * LatVelMod);
                Layer2Drive = FMath::Max(Layer2Drive, FMath::SmoothStep(0.18f, TS::LegacyGrassSpan, DriftIn) * LatVelMod);
                Layer3Drive = FMath::Max(Layer3Drive, FMath::SmoothStep(TS::LegacyScrubGain, 0.90f, DriftIn) * LatVelMod);
            }

            const float PowerNorm = (SlipPowerW > 100.f)
                ? FMath::Pow(FMath::Clamp(SlipPowerW / TA::SlipPowerRefW, TS::BrightMin, 1.8f), TA::SlipPowerExponent)
                : (TS::LegacyGrassSpan + TS::WetSprayPinkMix * FMath::Clamp(RhoEff, 0.f, 1.3f));

            const float BrakeSlipBite = FMath::SmoothStep(0.035f, 0.110f, NegSlip) * Moving;
            const float LegacySpinScale = (BurnoutAmt > 0.05f) ? (1.f - TS::SurfKerbMinWeight * BurnoutAmt) : 1.f;
            const float SpinWeight = (bFront ? TS::LegacyScrubGain : 1.08f) * LegacySpinScale;

            const float PostPeakCarcassYield = 1.f - TS::PostPeakCarcassYieldCoeff * Layer3Drive;
            const float ColdCarcassTaper = 1.f - TS::ChatterL3Weight * ColdFactor + TS::BrightBase * CookedFactor;
            const float CarcassAxleScale = (bFront ? TS::FrontCarcassScale : TS::RearCarcassScale) * PostPeakCarcassYield * ColdCarcassTaper;
            const float ChatterThermalScale = (1.f + TS::BrightBase * ColdFactor) * (1.f - TS::ChatterL3Weight * CookedFactor);
            const float ChatterAxleScale = (bFront ? TS::FrontChatterScale : TS::RearChatterScale) * ChatterThermalScale;
            const float ShearThermalScale = (1.f + TS::ChatterTrailWeight * ColdFactor) * (1.f - TS::ChatterTrailWeight * CookedFactor);
            const float ShearAxleScale   = (bFront ? TS::FrontShearScale : TS::RearShearScale) * ShearThermalScale;

            const float RawCarcass = (TS::CarcassL1Weight * Layer1Drive + TS::CarcassL2Weight * Layer2Drive + TS::CarcassBrakeBiteWeight * BrakeSlipBite
                + SpinWeight * SpinAmt + TS::CarcassLockWeight * LockupAmt) * Prof.ScrubMul * CarcassAxleScale;
            const float RawChatter = (TS::ChatterL2Weight * Layer2Drive + TS::ChatterTrailWeight * TrailCollapse + TS::ChatterL3Weight * Layer3Drive
                + TS::ChatterGrainWeight * GrainFactor * Layer1Drive + TS::ChatterL3Weight * SpinWeight * SpinAmt) * (1.f + Prof.GrainChatterBoost * GrainFactor)
                * ChatterAxleScale * ContactGround;
            const float RawShear   = (TS::ShearL3Weight * Layer3Drive + TS::ShearL2SqWeight * Layer2Drive * Layer2Drive
                + TS::ShearLockWeight * LockupAmt + TS::ShearSpinWeight * LegacySpinScale * FMath::SmoothStep(0.16f, 0.5f, SpinAmt))
                * Prof.SquealMul * WetSquealDamp * ShearAxleScale;

            TargetAxleCarcass[Axle][Side] = CarcassLoadW * HardW * EffectiveMotionGate * ContactGround * FMath::Min(RawCarcass * (TS::PowerNormBase + TS::PowerNormSpan * PowerNorm), TS::CarcassMaxCap);
            TargetAxleChatter[Axle][Side] = LoadW * HardW * EffectiveMotionGate * FMath::Min(RawChatter, TS::ChatterMaxCap);
            TargetAxleShear[Axle][Side]   = LoadW * HardW * EffectiveMotionGate * FMath::Min(RawShear, TS::ShearMaxCap);
            AxlePitch[Axle][Side]         = WheelPitch;
            AxleCold[Axle][Side]          = ColdFactor;
            AxleCooked[Axle][Side]        = CookedFactor;
            AxleGrain[Axle][Side]         = GrainFactor;
            AxleBright[Axle][Side]        = FMath::Clamp(
                TS::BrightBase + 0.14f * BrakeSlipBite + 0.36f * Layer2Drive + TS::ChatterL3Weight * Layer3Drive
                + TS::ChatterTrailWeight * LockupAmt + 0.18f * ColdFactor - TS::ChatterGrainWeight * CookedFactor + (bFront ? 0.16f : -0.14f),
                TS::BrightMin, 1.f);
            AxleVSlipNorm[Axle][Side]     = FMath::Clamp(FMath::Max(WheelRoadSpeedMps, VSlipTotal) / (TA::RefMaxSpeedKph * TA::KphToMps), 0.f, 1.2f);

            if ((bThisWheelAbsEdge && RhoEff > TA::Layer1OnsetRho) || (bKerbImpactEdge && Moving > 0.2f))
                bAxleChirpTrigger[Axle][Side] = true;

            const float RollMul = Moving * ContactGround * (TS::RollCurveBase + TS::RollCurveSpan * FMath::Sqrt(FMath::Max(SpeedNorm, 0.f)));
            TargetRoll[Side] += LoadW * HardW * RollMul;

            if (BurnoutAmt > TS::LoadMinRatio && HardW > TA::ActiveGainEpsilon)
            {
                const float BurnoutWeight = bFront ? TS::WetSprayPinkMix : 1.15f;
                const float BurnW = LoadW * HardW * EffectiveMotionGate * BurnoutWeight * BurnoutAmt * Prof.ScrubMul;
                TargetBurnout[Side] += BurnW;
                BurnoutTreadNum[Side] += FMath::Max(WheelTreadSpeedMps, FMath::Max(VSlipLon, TS::LegacyGrassMinKph)) * BurnW;
                BurnoutTreadDen[Side] += BurnW;
                BurnoutTempNum[Side]  += TFl * BurnW;
                BurnoutTempDen[Side]  += BurnW;
                BurnoutVSlipNum[Side] += FMath::Max(VSlipLon, VSlipTotal) * BurnW;
                BurnoutVSlipDen[Side] += BurnW;
                BurnoutPowerNum[Side] += SlipPowerW * BurnW;
                BurnoutPowerDen[Side] += BurnW;
            }

            const float LockupDrive = (LockupAmt + TS::BrightBase * Layer3Drive) * Prof.SquealMul * WetSquealDamp;
            const float LockW = LoadW * HardW * EffectiveMotionGate * FMath::Min(LockupDrive, TS::WetBodyGain);
            const float ShudderGate = FMath::SmoothStep(0.05f, TS::ChatterGrainWeight, LockupAmt);
            const float ShudderW = LoadW * HardW * EffectiveMotionGate * LockupAmt * ShudderGate * Prof.ScrubMul;
            TargetLockup[Side]      += LockW;
            TargetLockShudder[Side] += ShudderW;
            if (LockW > TA::ActiveGainEpsilon)
            {
                const float BaseLockHz = (bFront ? TA::LockBaseHzFront : TA::LockBaseHzRear) * Prof.PitchMul * TempPitchMul * LoadPitchMul
                    * (TS::ShearLockWeight + 0.18f * AxleVSlipNorm[Axle][Side]);
                LockFreqNum[Side] += BaseLockHz * LockW;
                LockFreqDen[Side] += LockW;
            }

            TargetAxleKerb[Axle][Side] = LoadW * KerbW * KerbRelief * Moving * (TS::LegacyKerbBase + TS::LegacyKerbSpan * SpeedNorm);
            AxleKerbRelief[Axle][Side] = KerbRelief;
            // Audio 2.1 Pillar D: Distance-locked per-wheel kerb rib-strike phase trigger.
            if (KerbW > 0.20f && WheelRoadSpeedMps > 2.f)
            {
                const float WheelRibPitchM = FMath::Clamp(SafeFiniteTire(W.KerbRibPitchM, TA::KerbDefaultRibPitchM), TA::KerbMinRibPitchM, TA::KerbMaxRibPitchM);
                if (bKerbImpactEdge)
                {
                    D.WheelKerbPhase[I] = 0.f;
                    D.WheelKerbImpactEnv[I] = FMath::Max(D.WheelKerbImpactEnv[I], FMath::Clamp(KerbW * KerbRelief * 0.95f, 0.25f, 1.35f));
                }
                else
                {
                    const float PrevPhase = D.WheelKerbPhase[I];
                    D.WheelKerbPhase[I] += (WheelRoadSpeedMps * SubDt) / WheelRibPitchM;
                    if (FMath::FloorToInt(D.WheelKerbPhase[I]) > FMath::FloorToInt(PrevPhase))
                    {
                        D.WheelKerbPhase[I] -= FMath::FloorToFloat(D.WheelKerbPhase[I]);
                        D.WheelKerbImpactEnv[I] = FMath::Max(D.WheelKerbImpactEnv[I], FMath::Clamp(KerbW * KerbRelief * 0.85f, 0.20f, 1.25f));
                    }
                }
            }
            else
            {
                D.WheelKerbPhase[I] = 0.f;
            }

            const float EffGravelNorm = FMath::Clamp(EffGravelMotionMps / (TA::RefMaxSpeedKph * TA::KphToMps), 0.f, 1.2f);
            const float TurfMotionGate = FMath::SmoothStep(TA::GrassMinSpeedMps, TA::GrassFullSpeedMps, EffGravelMotionMps);
            const float LooseMotionGate = FMath::SmoothStep(TA::GravelMinSpeedMps, TA::GravelFullSpeedMps, EffGravelMotionMps);
            const float OffSlipMod = 1.f + TS::ChatterTrailWeight * Unit(AlphaNorm * 0.5f + FMath::Abs(SignedKappa) + VSlipTotal * TS::WearPitchDrop);
            if (GrassW > TA::ActiveGainEpsilon)
            {
                const float GrassDrive = FMath::Max(
                    TurfMotionGate * (TS::LegacyGrassBase + TS::LegacyGrassSpan * FMath::Sqrt(FMath::Max(EffGravelNorm, 0.f))) * OffSlipMod,
                    GravelDustIn * TS::SurfKerbMinWeight);
                TargetGrass[Side] += LoadW * GrassW * GrassDrive;
                GrassSpeedNormSide[Side] = FMath::Max(GrassSpeedNormSide[Side], EffGravelNorm);
            }
            if (GravelW > TA::ActiveGainEpsilon)
            {
                const float GravelDrive = FMath::Max(
                    LooseMotionGate * (TS::LegacyGravelBase + TS::LegacyGravelSpan * FMath::Sqrt(FMath::Max(EffGravelNorm, 0.f))) * OffSlipMod,
                    GravelDustIn * 1.15f);
                TargetGravel[Side] += LoadW * GravelW * GravelDrive;
                GravelSpeedNormSide[Side] = FMath::Max(GravelSpeedNormSide[Side], EffGravelNorm);
            }

            if (WheelWet > 0.01f && HardW > 0.01f)
            {
                const float HydroSprayAtten = 1.f - TS::RollCurveSpan * WheelAquaplane;
                TargetWetSpray[Side] += LoadW * HardW * WheelWet * Moving * WetSpeedSqCurve * HydroSprayAtten;
                if (Prof.GrooveResonanceGain > 0.01f)
                    TargetWetGroove[Side] += LoadW * HardW * WheelWet * Moving * ContactGround * Prof.GrooveResonanceGain * (TS::LegacyScrubGain + TS::LegacyKerbBase * SpeedNorm);
            }
            if (WheelAquaplane > 0.15f && HardW > 0.01f)
            {
                const float AquaEnv = FMath::SmoothStep(0.15f, TS::RollCurveSpan, WheelAquaplane);
                TargetAquaWash[Side] += LoadW * HardW * Moving * AquaEnv * (TS::WetSprayPinkMix + TS::SurfWetFallbackMin * SpeedNorm);
            }

            const float Debris = Unit(SafeFiniteTire(W.TireDebris[I], 0.f));
            if (Debris > TA::MarblesMinDebris && HardW > 0.25f && Moving > 0.05f)
                TargetMarbles[Side] += LoadW * HardW * Moving * FMath::SmoothStep(TA::MarblesMinDebris, TS::SurfKerbMinWeight, Debris);
        }
        else
        {
            D.PrevWheelKerb[I] = 0.f;
        }

        // Cellasto bump-stop/packer & high-speed damper valve
        {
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
            if (AbsVcomp > SA::DamperVelOnsetMps)
            {
                const float VelNorm = FMath::SmoothStep(SA::DamperVelOnsetMps, SA::DamperVelFullMps, AbsVcomp);
                SideDamperVel[Side] = FMath::Max(SideDamperVel[Side], VelNorm);
            }
        }

        // Brake target accumulation (rendered cleanly in TourAudioBrakes.cpp)
        const bool bCornerLocked = (W.bWheelLocked[I] != 0u) || (LockupIn > 0.85f);
        if (FricTq > 1.f && MovingBrake > 0.001f)
        {
            const float MaxTq = bFront ? MaxBrkFrontNm : MaxBrkRearNm;
            const float FricLoad = FMath::Clamp(FricTq / MaxTq, 0.f, 1.4f);
            const float PresBar = FMath::Max(SafeFiniteTire(W.BrakePressureBar[I], 0.f), 0.f);
            const float PresNorm = (PresBar > 0.5f) ? FMath::Clamp(PresBar / BA::RefLinePressureBar, 0.f, 1.25f) : FricLoad;
            const float AxleW = bFront ? BA::FrontAxleWeight : BA::RearAxleWeight;
            const float DiscTempC = FMath::Max(SafeFiniteTire(W.BrakeDiscTempC[I], 40.f), SafeFiniteTire(W.BrakePadTempC[I], 40.f));

            TargetBrakeBite[Side] += AxleW * FricLoad * MovingBrake * (0.44f + 0.56f * FMath::Sqrt(FMath::Max(SpeedNorm, 0.f)));
            const float LowSpeedGroanWin = FMath::SmoothStep(BrkMat.LowGroanMinKph, BrkMat.LowGroanPeakLoKph, SpeedKph)
                * (1.f - FMath::SmoothStep(BrkMat.LowGroanPeakHiKph, BrkMat.LowGroanFadeOutKph, SpeedKph));
            TargetBrakeGroan[Side] += AxleW * FMath::SmoothStep(0.32f, 0.95f, FricLoad) * MovingBrake * (1.f - 0.85f * FMath::SmoothStep(75.f, 125.f, SpeedKph));
            if (LowSpeedGroanWin > 0.001f && !bCornerLocked)
                TargetBrakeLowGroan[Side] += AxleW * FMath::SmoothStep(0.10f, 0.65f, FricLoad) * LowSpeedGroanWin;
            if (!bCornerLocked)
            {
                const float WhirW = AxleW * FMath::SmoothStep(0.18f, 0.78f, FricLoad) * FMath::SmoothStep(BA::WhirMinSpeedKph, BA::WhirFullSpeedKph, SpeedKph);
                TargetBrakeWhir[Side] += WhirW;
                if (WhirW > 0.001f)
                {
                    const float RevHz = (WheelOmegaAbs > 1e-3f)
                        ? (WheelOmegaAbs / (2.f * UE_PI))
                        : (SpeedMps / (2.f * UE_PI * BA::DefaultDiscRadiusM));
                    BrakeTargets.WhirWheelRevHzNum[Side] += RevHz * WhirW;
                    BrakeTargets.WhirWheelRevHzDen[Side] += WhirW;
                }
            }

            const float ColdRamp = FMath::SmoothStep(BrkMat.SquealRampLoC, BrkMat.SquealRampHiC, DiscTempC);
            const float HotConverge = FMath::Lerp(1.0f, BrkMat.SquealHotFloorMul,
                FMath::SmoothStep(BrkMat.SquealHotStartC, BrkMat.SquealHotFullC, DiscTempC));
            const float OverheatLift = FMath::Lerp(HotConverge, BrkMat.SquealOverheatMul,
                FMath::SmoothStep(BrkMat.SquealOverheatStartC, BrkMat.SquealOverheatFullC, DiscTempC));
            const float PressWindow = FMath::SmoothStep(0.06f, 0.16f, PresNorm) * (1.f - 0.72f * FMath::SmoothStep(0.52f, 0.88f, PresNorm));
            const float SpeedWindow = FMath::SmoothStep(4.f, 22.f, SpeedKph) * (1.f - 0.28f * FMath::SmoothStep(195.f, 290.f, SpeedKph));
            const float SquealAmt = AxleW * BrkMat.SquealGainScale * ColdRamp * OverheatLift * PressWindow * SpeedWindow;
            TargetBrakeSqueal[Side] += SquealAmt;
            if (SquealAmt > 0.001f)
            {
                BrakeTargets.BrakeTempNum[Side] += DiscTempC * SquealAmt;
                BrakeTargets.BrakeTempDen[Side] += SquealAmt;
            }
        }
    }

    if (W.bBrakeAbsActive && SpeedKph > BA::AbsMinSpeedKph && !BrakeTargets.bAbsSideActive[0] && !BrakeTargets.bAbsSideActive[1])
    {
        BrakeTargets.bAbsSideActive[0] = BrakeTargets.bAbsSideActive[1] = true;
        BrakeTargets.AbsSideDuty[0] = BrakeTargets.AbsSideDuty[1] = 0.55f;
    }
    for (int32 S = 0; S < 2; ++S)
    {
        if (BrakeTargets.bAbsSideActive[S] && BrakeTargets.AbsSideDuty[S] <= 1e-4f)
            BrakeTargets.AbsSideDuty[S] = 0.45f;
    }

    for (int32 A = 0; A < 2; ++A)
    {
        for (int32 S = 0; S < 2; ++S)
        {
            SmoothAsymmetric(D.AxleCarcassGain[A][S], TargetAxleCarcass[A][S], SubTireAtk, SubTireRel);
            SmoothAsymmetric(D.AxleChatterGain[A][S], TargetAxleChatter[A][S], SubTireAtk, SubTireRel);
            SmoothAsymmetric(D.AxleShearGain[A][S],   TargetAxleShear[A][S],   SubTireAtk, SubTireRel);
            SmoothAsymmetric(D.AxleKerbGain[A][S],    TargetAxleKerb[A][S],    SubKerbAtk, SubKerbRel);
            if (bAxleChirpTrigger[A][S])
                D.AxleMicroChirpEnv[A][S] = FMath::Max(D.AxleMicroChirpEnv[A][S], 0.85f);
        }
    }

    D.RollGainL          += SubMed * (TargetRoll[0]       - D.RollGainL);
    D.RollGainR          += SubMed * (TargetRoll[1]       - D.RollGainR);
    SmoothAsymmetric(D.BurnoutGainL,     TargetBurnout[0],     SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.BurnoutGainR,     TargetBurnout[1],     SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.LockupGainL,      TargetLockup[0],      SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.LockupGainR,      TargetLockup[1],      SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.LockShudderGainL, TargetLockShudder[0], SubTireAtk, SubTireRel);
    SmoothAsymmetric(D.LockShudderGainR, TargetLockShudder[1], SubTireAtk, SubTireRel);
    D.GrassGainL         += SubMed * (TargetGrass[0]      - D.GrassGainL);
    D.GrassGainR         += SubMed * (TargetGrass[1]      - D.GrassGainR);
    D.GravelGainL        += SubMed * (TargetGravel[0]     - D.GravelGainL);
    D.GravelGainR        += SubMed * (TargetGravel[1]     - D.GravelGainR);
    D.WetSprayGainL      += SubMed * (TargetWetSpray[0]   - D.WetSprayGainL);
    D.WetSprayGainR      += SubMed * (TargetWetSpray[1]   - D.WetSprayGainR);
    D.WetGrooveGainL     += SubMed * (TargetWetGroove[0]  - D.WetGrooveGainL);
    D.WetGrooveGainR     += SubMed * (TargetWetGroove[1]  - D.WetGrooveGainR);
    D.AquaplaneWashGainL += SubMed * (TargetAquaWash[0]   - D.AquaplaneWashGainL);
    D.AquaplaneWashGainR += SubMed * (TargetAquaWash[1]   - D.AquaplaneWashGainR);
    D.MarblesGainL       += SubMed * (TargetMarbles[0]    - D.MarblesGainL);
    D.MarblesGainR       += SubMed * (TargetMarbles[1]    - D.MarblesGainR);
    D.SuspDmgHumGain[0]  += SubMed * (TargetSuspDmgHum[0] - D.SuspDmgHumGain[0]);
    D.SuspDmgHumGain[1]  += SubMed * (TargetSuspDmgHum[1] - D.SuspDmgHumGain[1]);
    if (D.SuspDmgHumGain[0] < 1e-4f && TargetSuspDmgHum[0] <= 0.f) D.SuspDmgHumGain[0] = 0.f;
    if (D.SuspDmgHumGain[1] < 1e-4f && TargetSuspDmgHum[1] <= 0.f) D.SuspDmgHumGain[1] = 0.f;

    const bool bAnyPuddleState = (SideMaxPuddleDepthMm[0] > 0.f || SideMaxPuddleDepthMm[1] > 0.f
        || D.PuddleSplashEnvL > 0.f || D.PuddleSplashEnvR > 0.f
        || D.AxlePuddleSplashEnv[0][0] > 0.f || D.AxlePuddleSplashEnv[0][1] > 0.f
        || D.AxlePuddleSplashEnv[1][0] > 0.f || D.AxlePuddleSplashEnv[1][1] > 0.f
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

        // Audio 2.1 Pillar D: Front-to-rear axle puddle stagger (independent per-axle rising-edge detection).
        for (int32 A = 0; A < 2; ++A)
        {
            for (int32 S = 0; S < 2; ++S)
            {
                D.AxlePuddleDebounce[A][S] = FMath::Max(0.f, D.AxlePuddleDebounce[A][S] - SubDt);
                const float DepthMm = AxlePuddleDepthMm[A][S];
                const float LoadAmt = FMath::Min(AxleHardLoad[A][S] * 1.85f, 1.35f);
                const bool bDeepAxle = (DepthMm >= TA::PuddleTriggerDepthMm) && (SpeedMps > TA::PuddleMinSpeedMps) && (LoadAmt > 0.01f);
                const bool bRisingAxle = bDeepAxle && (!D.bAxleInPuddle[A][S] || (DepthMm - D.AxlePrevPuddleDepth[A][S] >= 1.2f));
                if (bRisingAxle && D.AxlePuddleDebounce[A][S] <= 0.f)
                {
                    const float DepthNorm = FMath::Clamp((DepthMm - 1.1f) / 5.5f, 0.18f, 1.15f);
                    const float Amp = FMath::Clamp(DepthNorm * FMath::Max(PuddleSpeedScale, 0.25f) * LoadAmt, 0.15f, 1.35f);
                    D.AxlePuddleSplashEnv[A][S] = FMath::Max(D.AxlePuddleSplashEnv[A][S], Amp);
                    if (D.AxlePuddleSplashAtk[A][S] < 0.05f) D.AxlePuddleSplashAtk[A][S] = 0.05f;
                    D.AxlePuddleDebounce[A][S] = TA::PuddleDebounceSec;
                }
                D.bAxleInPuddle[A][S] = (DepthMm >= 1.1f);
                D.AxlePrevPuddleDepth[A][S] = DepthMm;
            }
        }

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
        const float PackerSustCoef = ComputeRateEnvCoef(SubDt, SA::PackerSustainSmoothHz);
        for (int32 A = 0; A < 2; ++A)
        {
            D.PackerThudSustain[A] += PackerSustCoef * (AxlePackerSustain[A] - D.PackerThudSustain[A]);
            if (D.PackerThudSustain[A] < 1e-4f && AxlePackerSustain[A] <= 0.f) D.PackerThudSustain[A] = 0.f;
            if (AxlePackerPanDen[A] > 1e-4f)
                D.PackerPan[A] = FMath::Clamp(AxlePackerPanNum[A] / AxlePackerPanDen[A], -0.8f, 0.8f);
        }
        const float DamperAtk = ComputeRateEnvCoef(SubDt, 90.f);
        const float DamperRel = ComputeTauEnvCoef(SubDt, SA::DamperValveDecaySec);
        SmoothAsymmetric(D.DamperHissEnvL, SideDamperVel[0], DamperAtk, DamperRel);
        SmoothAsymmetric(D.DamperHissEnvR, SideDamperVel[1], DamperAtk, DamperRel);
        if (D.DamperHissEnvL < 1e-4f && SideDamperVel[0] <= 0.f) D.DamperHissEnvL = 0.f;
        if (D.DamperHissEnvR < 1e-4f && SideDamperVel[1] <= 0.f) D.DamperHissEnvR = 0.f;
    }

    FAudioBusStrip& TireBus = Mixer.Bus(EAudioBus::TiresAndSurface);

    // 1) Asphalt tire-tread rolling bed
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

    // 2) Dual-Axle Stereo Physical Tire-at-the-Limit Synthesizer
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
            const float SideDetune = (S == 0) ? 1.0f : TS::SideDetuneRight;
            const float VNorm = AxleVSlipNorm[A][S];
            const float Pitch = AxlePitch[A][S];
            const float Cold = AxleCold[A][S];
            const float Cooked = AxleCooked[A][S];
            const float Grain = AxleGrain[A][S];

            ScStep[S] = double(FMath::Clamp((TS::ScrubStepBase + TS::ScrubStepVelSlope * VNorm) * Pitch * SideDetune, TS::ScrubStepMin, TS::ScrubStepMax)) * double(RateScale);
            SqStep[S] = double(FMath::Clamp((TS::SquealStepBase + TS::SquealStepVelSlope * VNorm + TS::SquealStepShearSlope * D.AxleShearGain[A][S]) * Pitch * SideDetune, TS::SquealStepMin, TS::SquealStepMax)) * double(RateScale);
            ScLpCoef[S] = ComputeScrubLpCoef(Rate, AxleBright[A][S]);
            const float ShearCutoffHz = FMath::Lerp(bFront ? TS::FrontShearWarmCutoffHz : TA::RearAxleShearLpHz,
                bFront ? TS::FrontShearCookedCutoffHz : TS::RearShearCookedCutoffHz, Cooked);
            ShearLpCoef[S] = ComputeOnePoleLpCoef(Rate, ShearCutoffHz);
            ShearLpMix[S] = bFront ? (TS::SurfKerbMinWeight * Cooked) : FMath::Clamp(TS::ScrubStepMin + TS::ChatterGrainWeight * Cooked, 0.f, TA::RearPanMain);

            const float GrainHz = FMath::Lerp(TA::ChatterGrainHzMin, TA::ChatterGrainHzMax,
                FMath::Clamp(TS::LegacyScrubGain * VNorm + TS::PackerPanSpread * Grain + 0.20f * D.AxleChatterGain[A][S], 0.f, 1.f));
            GrainLpCoef[S] = ComputeOnePoleLpCoef(Rate, GrainHz);

            const float TargetCarcHz = FMath::Clamp(FMath::Lerp(CarcHzLo, CarcHzHi, FMath::Clamp(VNorm, 0.f, 1.f)) * SideDetune * (1.f + TS::SpinPosSlipLo * Cold - 0.14f * Cooked), TS::CarcassMinHz, TS::CarcassMaxHz);
            if (D.AxleCarcassGain[A][S] > TA::ActiveSampleEpsilon && FMath::Abs(TargetCarcHz - D.LastCarcassHz[A][S]) > TS::RetuneCarcassDeltaHz)
            {
                D.AxleCarcassBp[A][S].Tune(Rate, TargetCarcHz, CarcQ);
                D.LastCarcassHz[A][S] = TargetCarcHz;
            }

            const float ThermalChatMul = 1.f + 0.14f * Cold - 0.18f * Cooked;
            const float TargetChatHz0 = FMath::Clamp(ChatBase0 * (TS::ShearL3Weight + TS::CarcassL2Weight * VNorm) * ThermalChatMul * SideDetune, TS::ChatterMinHz0, TS::ChatterMaxHz0);
            const float TargetChatHz1 = FMath::Clamp(ChatBase1 * (TS::ShearL3Weight + TS::CarcassL2Weight * VNorm) * ThermalChatMul * SideDetune, TS::ChatterMinHz1, TS::ChatterMaxHz1);
            const float QScale = FMath::Clamp(1.f - Prof.WearDullFactor * Cooked + 0.16f * Grain, TS::ChatterQScaleMin, TS::ChatterQScaleMax);
            ChatQNorm[S] = FMath::Sqrt(QScale);
            if ((D.AxleChatterGain[A][S] > TA::ActiveSampleEpsilon || D.AxleMicroChirpEnv[A][S] > TA::ActiveSampleEpsilon)
                && (FMath::Abs(TargetChatHz0 - D.LastChatterHz[A][S]) > TS::RetuneChatterDeltaHz || FMath::Abs(QScale - D.LastChatterQ[A][S]) > TS::RetuneChatterDeltaQ))
            {
                D.AxleChatterBp0[A][S].Tune(Rate, TargetChatHz0, ChatBaseQ0 * QScale);
                D.AxleChatterBp1[A][S].Tune(Rate, TargetChatHz1, ChatBaseQ1 * QScale);
                D.LastChatterHz[A][S] = TargetChatHz0;
                D.LastChatterQ[A][S] = QScale;
            }

            CarcG[S]  = D.AxleCarcassGain[A][S] * Prof.CarcassGain;
            ChatG[S]  = D.AxleChatterGain[A][S] * Prof.ChatterGain * ChatQNorm[S];
            ShearG[S] = D.AxleShearGain[A][S]   * Prof.ShearGain;
            ChirpBoost[S] = bFront ? TS::FrontChirpBoost : TS::RearChirpBoost;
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
                    const float ModalSig = FastTanh((0.72f * M0 + 0.52f * M1) * TS::ModalDriveScale);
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

    // 2a) Braking Lockup Dual-Formant Howl + 160-320 Hz Flat-Spot Scrub Shudder
    if (D.LockupGainL > TA::ActiveGainEpsilon || D.LockupGainR > TA::ActiveGainEpsilon ||
        D.LockShudderGainL > TA::ActiveGainEpsilon || D.LockShudderGainR > TA::ActiveGainEpsilon)
    {
        const float LockHzL = FMath::Clamp((LockFreqDen[0] > 1e-4f) ? (LockFreqNum[0] / LockFreqDen[0]) : (TA::LockBaseHzFront * Prof.PitchMul), TS::LockMinHz, TS::LockMaxHz);
        const float LockHzR = FMath::Clamp(((LockFreqDen[1] > 1e-4f) ? (LockFreqNum[1] / LockFreqDen[1]) : (TA::LockBaseHzFront * Prof.PitchMul)) * TS::LockRightDetune, TS::LockMinHz, TS::LockMaxHz);
        if (D.LockupGainL > TA::ActiveSampleEpsilon && FMath::Abs(LockHzL - D.LastLockHzL) > 6.f)
        {
            D.LockBp1L.Tune(Rate, LockHzL, TA::LockBp1Q);
            D.LockBp2L.Tune(Rate, FMath::Min(LockHzL * TA::LockBp2Ratio, TS::LockBp2MaxHz), TA::LockBp2Q);
            D.LastLockHzL = LockHzL;
        }
        if (D.LockupGainR > TA::ActiveSampleEpsilon && FMath::Abs(LockHzR - D.LastLockHzR) > 6.f)
        {
            D.LockBp1R.Tune(Rate, LockHzR, TA::LockBp1Q);
            D.LockBp2R.Tune(Rate, FMath::Min(LockHzR * TA::LockBp2Ratio, TS::LockBp2MaxHz), TA::LockBp2Q);
            D.LastLockHzR = LockHzR;
        }
        const float ShudderHzL = FMath::Clamp(TA::LockShudderBaseHz + TA::LockShudderSpanHz * SpeedNorm, TS::LockShudderMinHz, TS::LockShudderMaxHz);
        const float ShudderHzR = FMath::Clamp(ShudderHzL * TS::LockShudderRightDetune, TS::LockShudderMinHz, TS::LockShudderMaxHz);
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
        const float FlutLpCoef = ComputeOnePoleLpCoef(Rate, TS::LockFlutBaseHz + TS::LockFlutSpeedHz * SpeedNorm);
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
                const float FlutL = TS::LockFlutBase + TS::LockFlutDepth * FMath::Clamp(D.LockFlutterLpL * TS::LockFlutScale, -1.f, 1.f);
                if (LkGL > TA::ActiveSampleEpsilon)
                {
                    const float ResL = TS::LockBp1Weight * D.LockBp1L.Tick(Nz) + TS::LockBp2Weight * D.LockBp2L.Tick(Nz);
                    SideL += FastTanh(ResL * TS::LockDriveScale) * FlutL * LkGL;
                }
                if (ShGL > TA::ActiveSampleEpsilon)
                    SideL += FastTanh(D.LockShudderBpL.Tick(Nz * TA::BurnoutBodyQ) * TS::ShudderDriveScale) * FlutL * ShGL;
            }
            if (LkGR > TA::ActiveSampleEpsilon || ShGR > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                D.LockFlutterLpR += FlutLpCoef * (Nz - D.LockFlutterLpR);
                const float FlutR = TS::LockFlutBase + TS::LockFlutDepth * FMath::Clamp(D.LockFlutterLpR * TS::LockFlutScale, -1.f, 1.f);
                if (LkGR > TA::ActiveSampleEpsilon)
                {
                    const float ResR = TS::LockBp1Weight * D.LockBp1R.Tick(Nz) + TS::LockBp2Weight * D.LockBp2R.Tick(Nz);
                    SideR += FastTanh(ResR * TS::LockDriveScale) * FlutR * LkGR;
                }
                if (ShGR > TA::ActiveSampleEpsilon)
                    SideR += FastTanh(D.LockShudderBpR.Tick(Nz * TA::BurnoutBodyQ) * TS::ShudderDriveScale) * FlutR * ShGR;
            }
            TireBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            TireBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }

    // 2b) Longitudinal Burnout / Wheelspin Roar & Chirp
    if (D.BurnoutGainL > TA::ActiveGainEpsilon || D.BurnoutGainR > TA::ActiveGainEpsilon)
    {
        const float TreadL = (BurnoutTreadDen[0] > 1e-4f) ? (BurnoutTreadNum[0] / BurnoutTreadDen[0]) : TS::BurnoutDefaultTreadMps;
        const float TreadR = (BurnoutTreadDen[1] > 1e-4f) ? (BurnoutTreadNum[1] / BurnoutTreadDen[1]) : TS::BurnoutDefaultTreadMps;
        const float TempL  = (BurnoutTempDen[0]  > 1e-4f) ? (BurnoutTempNum[0]  / BurnoutTempDen[0])  : TS::BurnoutDefaultTempC;
        const float TempR  = (BurnoutTempDen[1]  > 1e-4f) ? (BurnoutTempNum[1]  / BurnoutTempDen[1])  : TS::BurnoutDefaultTempC;
        const float VSlipL = (BurnoutVSlipDen[0] > 1e-4f) ? (BurnoutVSlipNum[0] / BurnoutVSlipDen[0]) : TreadL;
        const float VSlipR = (BurnoutVSlipDen[1] > 1e-4f) ? (BurnoutVSlipNum[1] / BurnoutVSlipDen[1]) : TreadR;
        const float PowerL = (BurnoutPowerDen[0] > 1e-4f) ? (BurnoutPowerNum[0] / BurnoutPowerDen[0]) : 0.f;
        const float PowerR = (BurnoutPowerDen[1] > 1e-4f) ? (BurnoutPowerNum[1] / BurnoutPowerDen[1]) : 0.f;

        const float HeatL = FMath::Clamp((TempL - TS::BurnoutHeatRefC) / TS::BurnoutHeatSpanC, 0.f, 1.f);
        const float HeatR = FMath::Clamp((TempR - TS::BurnoutHeatRefC) / TS::BurnoutHeatSpanC, 0.f, 1.f);
        const float VNormL = FMath::Clamp((VSlipL - TS::BurnoutSlipRefMps) / TS::BurnoutSlipSpanMps, 0.f, 1.f);
        const float VNormR = FMath::Clamp((VSlipR - TS::BurnoutSlipRefMps) / TS::BurnoutSlipSpanMps, 0.f, 1.f);
        const float PNormL = FMath::Clamp(PowerL / TA::BurnoutPowerRefW, 0.f, 1.f);
        const float PNormR = FMath::Clamp(PowerR / TA::BurnoutPowerRefW, 0.f, 1.f);

        const double BedStepL = double(FMath::Clamp((0.74f + 0.022f * TreadL) * Prof.PitchMul * 0.92f, 0.68f, 1.55f)) * double(RateScale);
        const double BedStepR = double(FMath::Clamp((0.74f + 0.022f * TreadR) * Prof.PitchMul * 0.935f, 0.68f, 1.58f)) * double(RateScale);

        const float BedLpCoefL = ComputeBurnoutLpCoef(Rate, 0.35f * VNormL + 0.40f * HeatL + 0.25f * FMath::Max(PNormL, D.BurnoutGainL));
        const float BedLpCoefR = ComputeBurnoutLpCoef(Rate, 0.35f * VNormR + 0.40f * HeatR + 0.25f * FMath::Max(PNormR, D.BurnoutGainR));

        const float BodyHzL = FMath::Clamp((TA::BurnoutBodyBaseHzL + TA::BurnoutBodySpeedSpanHz * VNormL) * Prof.PitchMul * 0.92f, TS::BurnoutBodyMinHz, TS::BurnoutBodyMaxHzL);
        const float BodyHzR = FMath::Clamp((TA::BurnoutBodyBaseHzR + TA::BurnoutBodySpeedSpanHz * VNormR) * Prof.PitchMul * 0.92f, TS::BurnoutBodyMinHz, TS::BurnoutBodyMaxHzR);
        const float ChirpHzL = FMath::Clamp((TA::BurnoutChirpBaseHzL + TA::BurnoutChirpSpeedSpanHz * VNormL + TA::BurnoutChirpHeatSpanHz * HeatL) * Prof.PitchMul * 0.94f, TS::BurnoutChirpMinHz, TS::BurnoutChirpMaxHz);
        const float ChirpHzR = FMath::Clamp((TA::BurnoutChirpBaseHzR + TA::BurnoutChirpSpeedSpanHz * VNormR + TA::BurnoutChirpHeatSpanHz * HeatR) * Prof.PitchMul * 0.94f, TS::BurnoutChirpMinHz, TS::BurnoutChirpMaxHz);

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

        const float BurnFlutCoefL = ComputeOnePoleLpCoef(Rate, TS::BurnoutFlutBaseHz + TS::BurnoutFlutSpeedHz * VNormL);
        const float BurnFlutCoefR = ComputeOnePoleLpCoef(Rate, TS::BurnoutFlutBaseHz + TS::BurnoutFlutSpeedHz * VNormR);
        const float BGL = D.BurnoutGainL * TA::BurnoutMasterGain;
        const float BGR = D.BurnoutGainR * TA::BurnoutMasterGain;
        const float ChirpMixL = (TS::PostPeakCarcassYieldCoeff + TS::ChatterL3Weight * HeatL + 0.18f * VNormL) * Prof.SquealMul;
        const float ChirpMixR = (TS::PostPeakCarcassYieldCoeff + TS::ChatterL3Weight * HeatR + 0.18f * VNormR) * Prof.SquealMul;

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
                const float Flut = TS::BurnoutFlutBase + TS::BurnoutFlutDepth * FMath::Clamp(D.BurnoutFlutterLpL * TS::LockFlutScale, -1.f, 1.f);
                const float Body = D.BurnoutBodyBpL.Tick(Nz * TS::RollCurveSpan + RawScrubL * TS::LockNegSlipHiLocked) * TA::RearPanMain;
                const float Chirp = D.BurnoutChirpBpL.Tick(Nz * TS::LegacyKerbBase + RawScrubL * TS::LegacyScrubGain) * ChirpMixL;
                SideL = FastTanh((D.BurnoutBedLpL * TA::RearPanMain + Body + Chirp) * TS::BurnoutDriveScale) * Flut * BGL;
            }
            if (BGR > TA::ActiveSampleEpsilon)
            {
                float RawScrubR = 0.f;
                SampleLoopCubic(Bank->TrackTireScrub, D.BurnoutScrubPosR, BedStepR, Tmp, RawScrubR);
                D.BurnoutBedLpR += BedLpCoefR * (RawScrubR - D.BurnoutBedLpR);
                const float Nz = Rng.NextSigned();
                D.BurnoutFlutterLpR += BurnFlutCoefR * (Nz - D.BurnoutFlutterLpR);
                const float Flut = TS::BurnoutFlutBase + TS::BurnoutFlutDepth * FMath::Clamp(D.BurnoutFlutterLpR * TS::LockFlutScale, -1.f, 1.f);
                const float Body = D.BurnoutBodyBpR.Tick(Nz * TS::RollCurveSpan + RawScrubR * TS::LockNegSlipHiLocked) * TA::RearPanMain;
                const float Chirp = D.BurnoutChirpBpR.Tick(Nz * TS::LegacyKerbBase + RawScrubR * TS::LegacyScrubGain) * ChirpMixR;
                SideR = FastTanh((D.BurnoutBedLpR * TA::RearPanMain + Body + Chirp) * TS::BurnoutDriveScale) * Flut * BGR;
            }
            TireBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            TireBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }

    // 3) Decoupled Distance-Locked Kerb Engine (procedural rib-strike impulses + TrackKerbRumble layer)
    const bool bAnyKerb =
        (D.AxleKerbGain[0][0] > TA::ActiveGainEpsilon || D.AxleKerbGain[0][1] > TA::ActiveGainEpsilon ||
         D.AxleKerbGain[1][0] > TA::ActiveGainEpsilon || D.AxleKerbGain[1][1] > TA::ActiveGainEpsilon ||
         D.WheelKerbImpactEnv[0] > TA::ActiveSampleEpsilon || D.WheelKerbImpactEnv[1] > TA::ActiveSampleEpsilon ||
         D.WheelKerbImpactEnv[2] > TA::ActiveSampleEpsilon || D.WheelKerbImpactEnv[3] > TA::ActiveSampleEpsilon);
    if (bAnyKerb)
    {
        const float RibPitchM = FMath::Clamp(SafeFiniteTire(W.KerbRibPitchM, TA::KerbDefaultRibPitchM), TA::KerbMinRibPitchM, TA::KerbMaxRibPitchM);
        const double KerbStep = double(FMath::Clamp((SpeedMps / RibPitchM) / TA::KerbNominalRibsPerSec, TA::KerbStepMin, TA::KerbStepMax)) * double(RateScale);
        const float RibEnvCoef = ComputeOnePoleLpCoef(Rate, TS::KerbRibEnvLpHz);
        const float StrikeDecay = FMath::Exp(-Dt / 0.011f);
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
                const int32 WI_L = (A << 1);
                const int32 WI_R = (A << 1) | 1;
                const float gL = D.AxleKerbGain[A][0];
                const float gR = D.AxleKerbGain[A][1];
                if (gL > TA::ActiveSampleEpsilon || D.WheelKerbImpactEnv[WI_L] > TA::ActiveSampleEpsilon)
                {
                    const float AbsK = FMath::Abs(KL);
                    D.AxleKerbRibEnv[A][0] += RibEnvCoef * (AbsK - D.AxleKerbRibEnv[A][0]);
                    const float PulseL = FMath::Max(AbsK - D.AxleKerbRibEnv[A][0], 0.f) * AxleKerbRelief[A][0];
                    const float StrikeL = D.WheelKerbImpactEnv[WI_L];
                    const float NzL = Rng.NextSigned();
                    const float ThudL = D.AxleKerbChassisBp[A][0].Tick((PulseL * 0.65f + StrikeL * 0.95f) * NzL * TS::KerbChassisExciteScale) * TA::KerbChassisThudGain;
                    const float SidewallL = (StrikeL > 0.002f) ? (D.KerbSidewallBp[A][0].Tick(StrikeL * NzL * 2.2f) * 0.55f) : 0.f;
                    OutL += (KL * (TA::KerbRibGain * 0.65f) + ThudL + SidewallL) * FMath::Max(gL, StrikeL * 0.45f);
                    if (StrikeL > 0.f)
                    {
                        D.WheelKerbImpactEnv[WI_L] = StrikeL * StrikeDecay;
                        if (D.WheelKerbImpactEnv[WI_L] < TA::ActiveSampleEpsilon) D.WheelKerbImpactEnv[WI_L] = 0.f;
                    }
                }
                if (gR > TA::ActiveSampleEpsilon || D.WheelKerbImpactEnv[WI_R] > TA::ActiveSampleEpsilon)
                {
                    const float AbsK = FMath::Abs(KR);
                    D.AxleKerbRibEnv[A][1] += RibEnvCoef * (AbsK - D.AxleKerbRibEnv[A][1]);
                    const float PulseR = FMath::Max(AbsK - D.AxleKerbRibEnv[A][1], 0.f) * AxleKerbRelief[A][1];
                    const float StrikeR = D.WheelKerbImpactEnv[WI_R];
                    const float NzR = Rng.NextSigned();
                    const float ThudR = D.AxleKerbChassisBp[A][1].Tick((PulseR * 0.65f + StrikeR * 0.95f) * NzR * TS::KerbChassisExciteScale) * TA::KerbChassisThudGain;
                    const float SidewallR = (StrikeR > 0.002f) ? (D.KerbSidewallBp[A][1].Tick(StrikeR * NzR * 2.2f) * 0.55f) : 0.f;
                    OutR += (KR * (TA::KerbRibGain * 0.65f) + ThudR + SidewallR) * FMath::Max(gR, StrikeR * 0.45f);
                    if (StrikeR > 0.f)
                    {
                        D.WheelKerbImpactEnv[WI_R] = StrikeR * StrikeDecay;
                        if (D.WheelKerbImpactEnv[WI_R] < TA::ActiveSampleEpsilon) D.WheelKerbImpactEnv[WI_R] = 0.f;
                    }
                }
            }
            TireBus.BufL[I] += OutL * TA::KerbPanMain + OutR * TA::KerbPanCross;
            TireBus.BufR[I] += OutR * TA::KerbPanMain + OutL * TA::KerbPanCross;
        }
    }

    // 3b) Audio 2.1 Pillar D: Post-Lockup Persistent Wheel-Synchronous Flat-Spot Carcass Thump (0 CPU when undamaged)
    const bool bAnyFlatSpot =
        (FlatSpotWheelHz[0] > 0.f || FlatSpotWheelHz[1] > 0.f || FlatSpotWheelHz[2] > 0.f || FlatSpotWheelHz[3] > 0.f ||
         D.FlatSpotPulseEnv[0] > TA::ActiveSampleEpsilon || D.FlatSpotPulseEnv[1] > TA::ActiveSampleEpsilon);
    if (bAnyFlatSpot)
    {
        const float FlatDecay = FMath::Exp(-Dt / 0.014f);
        const float FlatHoodBoost = FMath::Lerp(1.0f, 1.38f, Unit(State.Hood));
        for (int32 WIdx = 0; WIdx < NumWheels; ++WIdx)
        {
            if (FlatSpotWheelHz[WIdx] > 0.f && D.FlatSpotSeverity[WIdx] > 0.03f)
            {
                const float PrevPh = D.FlatSpotPhase[WIdx];
                D.FlatSpotPhase[WIdx] += FlatSpotWheelHz[WIdx] * SubDt;
                if (FMath::FloorToInt(D.FlatSpotPhase[WIdx]) > FMath::FloorToInt(PrevPh))
                {
                    D.FlatSpotPhase[WIdx] -= FMath::FloorToFloat(D.FlatSpotPhase[WIdx]);
                    const int32 S = (WIdx & 1);
                    const float ThumpAmp = D.FlatSpotSeverity[WIdx] * FMath::Clamp(FlatSpotWheelLoad[WIdx] * 1.4f, 0.25f, 1.2f)
                        * FMath::SmoothStep(3.f, 14.f, FlatSpotWheelHz[WIdx]);
                    D.FlatSpotPulseEnv[S] = FMath::Max(D.FlatSpotPulseEnv[S], ThumpAmp);
                }
            }
        }
        if (D.FlatSpotPulseEnv[0] > TA::ActiveSampleEpsilon || D.FlatSpotPulseEnv[1] > TA::ActiveSampleEpsilon)
        {
            for (int32 I = 0; I < Count; ++I)
            {
                float FL = 0.f, FR = 0.f;
                if (D.FlatSpotPulseEnv[0] > TA::ActiveSampleEpsilon)
                {
                    FL = D.FlatSpotBp[0].Tick(Rng.NextSigned() * 2.4f) * D.FlatSpotPulseEnv[0] * 0.42f * FlatHoodBoost;
                    D.FlatSpotPulseEnv[0] *= FlatDecay;
                    if (D.FlatSpotPulseEnv[0] < TA::ActiveSampleEpsilon) D.FlatSpotPulseEnv[0] = 0.f;
                }
                if (D.FlatSpotPulseEnv[1] > TA::ActiveSampleEpsilon)
                {
                    FR = D.FlatSpotBp[1].Tick(Rng.NextSigned() * 2.4f) * D.FlatSpotPulseEnv[1] * 0.42f * FlatHoodBoost;
                    D.FlatSpotPulseEnv[1] *= FlatDecay;
                    if (D.FlatSpotPulseEnv[1] < TA::ActiveSampleEpsilon) D.FlatSpotPulseEnv[1] = 0.f;
                }
                TireBus.BufL[I] += FL * TA::SidePanMain + FR * TA::SidePanCross;
                TireBus.BufR[I] += FR * TA::SidePanMain + FL * TA::SidePanCross;
            }
        }
    }

    // 4) Stereo Real-Surface Grass / Turf
    if (D.GrassGainL > TA::ActiveGainEpsilon || D.GrassGainR > TA::ActiveGainEpsilon)
    {
        const double TurfStepL = double(FMath::Clamp(TS::GrassStepBase + TS::GrassStepSlope * GrassSpeedNormSide[0], TS::GrassStepMin, TS::GrassStepMax)) * double(RateScale);
        const double TurfStepR = double(FMath::Clamp(TS::GrassStepBase + TS::GrassStepSlope * GrassSpeedNormSide[1], TS::GrassStepMin, TS::GrassStepMax)) * double(RateScale) * double(TS::GrassRightDetune);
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

    // 5) Stereo Real-Surface Gravel Trap + Pebble-Ping Chatter
    if (D.GravelGainL > TA::ActiveGainEpsilon || D.GravelGainR > TA::ActiveGainEpsilon || D.PingEnvL > TA::ActiveGainEpsilon || D.PingEnvR > TA::ActiveGainEpsilon)
    {
        const double GrStepL = double(FMath::Clamp(TS::GravelStepBase + TS::GravelStepSlope * GravelSpeedNormSide[0], TS::GravelStepMin, TS::GravelStepMax)) * double(RateScale);
        const double GrStepR = double(FMath::Clamp(TS::GravelStepBase + TS::GravelStepSlope * GravelSpeedNormSide[1], TS::GravelStepMin, TS::GravelStepMax)) * double(RateScale) * double(TS::GravelRightDetune);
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
            if (GL > TA::ActiveSampleEpsilon) { float SampleL = 0.f; SampleLoopCubic(Bank->TrackGravelLoose, D.GravelPosL, GrStepL, SampleL, Tmp); SideL += SampleL * GL; }
            if (GR > TA::ActiveSampleEpsilon) { float SampleR = 0.f; SampleLoopCubic(Bank->TrackGravelLoose, D.GravelPosR, GrStepR, Tmp, SampleR); SideR += SampleR * GR; }
            if (D.PingEnvL > TA::ActiveSampleEpsilon)
            {
                D.PingPhaseL += PingStepL; if (D.PingPhaseL >= 1.f) D.PingPhaseL -= 1.f;
                SideL += Rng.NextSigned() * D.PingClickEnvL * TS::GravelPingClickGain
                       + FMath::Sin(2.f * UE_PI * D.PingPhaseL) * (0.55f + 0.45f * Rng.NextSigned()) * D.PingEnvL * TS::GravelPingToneGain;
                D.PingEnvL *= D.PingDecayL; D.PingClickEnvL *= ClickDecay;
            }
            if (D.PingEnvR > TA::ActiveSampleEpsilon)
            {
                D.PingPhaseR += PingStepR; if (D.PingPhaseR >= 1.f) D.PingPhaseR -= 1.f;
                SideR += Rng.NextSigned() * D.PingClickEnvR * TS::GravelPingClickGain
                       + FMath::Sin(2.f * UE_PI * D.PingPhaseR) * (0.55f + 0.45f * Rng.NextSigned()) * D.PingEnvR * TS::GravelPingToneGain;
                D.PingEnvR *= D.PingDecayR; D.PingClickEnvR *= ClickDecay;
            }
            TireBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            TireBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }

    // 5b) Marbles Pickup
    if (D.MarblesGainL > TA::ActiveGainEpsilon || D.MarblesGainR > TA::ActiveGainEpsilon ||
        D.MarbleEnvL > TA::ActiveSampleEpsilon || D.MarbleEnvR > TA::ActiveSampleEpsilon)
    {
        const float MarbleRate = (TA::MarblesTickBaseRateHz + TA::MarblesTickSpeedRateHz * SpeedNorm) * SubDt;
        if (D.MarblesGainL > 0.015f && D.MarbleEnvL < 0.20f && Rng.NextUnit() < MarbleRate * FMath::Min(D.MarblesGainL * 1.4f, 1.f))
        {
            D.MarbleEnvL = (0.40f + 0.60f * Rng.NextUnit()) * FMath::Min(D.MarblesGainL, 1.1f);
            D.MarbleFreqL = TA::MarblesFreqMinHz + TA::MarblesFreqSpanHz * Rng.NextUnit();
            D.MarbleDecayL = FMath::Exp(-Dt / (TA::MarblesTickDecayMinSec + TA::MarblesTickDecaySpanSec * Rng.NextUnit()));
            D.MarblePhaseL = D.MarbleThumpPhaseL = 0.f;
        }
        if (D.MarblesGainR > 0.015f && D.MarbleEnvR < 0.20f && Rng.NextUnit() < MarbleRate * FMath::Min(D.MarblesGainR * 1.4f, 1.f))
        {
            D.MarbleEnvR = (0.40f + 0.60f * Rng.NextUnit()) * FMath::Min(D.MarblesGainR, 1.1f);
            D.MarbleFreqR = TA::MarblesFreqMinHz + TA::MarblesFreqSpanHz * Rng.NextUnit();
            D.MarbleDecayR = FMath::Exp(-Dt / (TA::MarblesTickDecayMinSec + TA::MarblesTickDecaySpanSec * Rng.NextUnit()));
            D.MarblePhaseR = D.MarbleThumpPhaseR = 0.f;
        }
        const float MStepL = D.MarbleFreqL * Dt;
        const float MStepR = D.MarbleFreqR * Dt;
        const float ArchStep = TA::MarblesArchThumpHz * Dt;

        for (int32 I = 0; I < Count; ++I)
        {
            float OutL = 0.f, OutR = 0.f;
            if (D.MarbleEnvL > TA::ActiveSampleEpsilon)
            {
                D.MarblePhaseL += MStepL; if (D.MarblePhaseL >= 1.f) D.MarblePhaseL -= 1.f;
                D.MarbleThumpPhaseL += ArchStep; if (D.MarbleThumpPhaseL >= 1.f) D.MarbleThumpPhaseL -= 1.f;
                const float SoftTap = FMath::Sin(2.f * UE_PI * D.MarblePhaseL) * (0.70f + 0.30f * Rng.NextSigned());
                const float ArchThump = FMath::Sin(2.f * UE_PI * D.MarbleThumpPhaseL) * TS::MarbleArchThumpScale;
                OutL = (SoftTap + ArchThump) * D.MarbleEnvL * TA::MarblesMasterGain;
                D.MarbleEnvL *= D.MarbleDecayL;
                if (D.MarbleEnvL < TA::ActiveSampleEpsilon) D.MarbleEnvL = 0.f;
            }
            if (D.MarbleEnvR > TA::ActiveSampleEpsilon)
            {
                D.MarblePhaseR += MStepR; if (D.MarblePhaseR >= 1.f) D.MarblePhaseR -= 1.f;
                D.MarbleThumpPhaseR += ArchStep; if (D.MarbleThumpPhaseR >= 1.f) D.MarbleThumpPhaseR -= 1.f;
                const float SoftTap = FMath::Sin(2.f * UE_PI * D.MarblePhaseR) * (0.70f + 0.30f * Rng.NextSigned());
                const float ArchThump = FMath::Sin(2.f * UE_PI * D.MarbleThumpPhaseR) * TS::MarbleArchThumpScale;
                OutR = (SoftTap + ArchThump) * D.MarbleEnvR * TA::MarblesMasterGain;
                D.MarbleEnvR *= D.MarbleDecayR;
                if (D.MarbleEnvR < TA::ActiveSampleEpsilon) D.MarbleEnvR = 0.f;
            }
            TireBus.BufL[I] += OutL * TA::SidePanMain + OutR * TA::SidePanCross;
            TireBus.BufR[I] += OutR * TA::SidePanMain + OutL * TA::SidePanCross;
        }
    }

    // 5c) Audio 2.0 Wave 2.0-A: Physics 1.6 Damaged-Corner Directional Suspension Bearing Hum & Loose Kerb Rattle
    // Strictly 0-cost bypassed when all DamageCornerSusp[0..3] <= 0.10!
    if (D.SuspDmgHumGain[0] > TA::ActiveGainEpsilon || D.SuspDmgHumGain[1] > TA::ActiveGainEpsilon ||
        D.SuspRattleEnv[0] > TA::ActiveSampleEpsilon || D.SuspRattleEnv[1] > TA::ActiveSampleEpsilon)
    {
        const float RattleDecay = FMath::Exp(-Dt / DAA::SuspRattleDecaySec);
        for (int32 S = 0; S < 2; ++S)
        {
            if (D.SuspDmgHumGain[S] > TA::ActiveSampleEpsilon)
            {
                const float AvgOmega = (SuspDmgOmegaDen[S] > 1e-4f) ? (SuspDmgOmegaNum[S] / SuspDmgOmegaDen[S]) : (SpeedMps / TA::DefaultWheelRadiusM);
                const float HumHz = FMath::Clamp(DAA::SuspHumHzBase + DAA::SuspHumHzSpan * Unit(AvgOmega / DAA::SuspHumOmegaRef),
                    DAA::SuspHumHzBase, DAA::SuspHumHzBase + DAA::SuspHumHzSpan);
                if (FMath::Abs(HumHz - D.LastSuspDmgHumHz[S]) > 6.f || D.LastSuspDmgHumHz[S] <= 0.f)
                {
                    D.SuspDmgHumBp[S].Tune(Rate, HumHz * (S == 0 ? 1.f : TS::SideDetuneRight), DAA::SuspHumQ);
                    D.LastSuspDmgHumHz[S] = HumHz;
                }
            }
        }
        const float HumGL = D.SuspDmgHumGain[0] * DAA::SuspHumGain;
        const float HumGR = D.SuspDmgHumGain[1] * DAA::SuspHumGain;
        for (int32 I = 0; I < Count; ++I)
        {
            float SideL = 0.f, SideR = 0.f;
            if (HumGL > TA::ActiveSampleEpsilon || D.SuspRattleEnv[0] > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                if (HumGL > TA::ActiveSampleEpsilon) SideL += D.SuspDmgHumBp[0].Tick(Nz) * HumGL;
                if (D.SuspRattleEnv[0] > TA::ActiveSampleEpsilon)
                {
                    SideL += (D.SuspRattleLowBp[0].Tick(Nz * 1.4f) * 0.72f + D.SuspRattleHighBp[0].Tick(Nz) * 0.48f) * D.SuspRattleEnv[0] * DAA::SuspRattleGain;
                    D.SuspRattleEnv[0] *= RattleDecay;
                    if (D.SuspRattleEnv[0] < TA::ActiveSampleEpsilon) D.SuspRattleEnv[0] = 0.f;
                }
            }
            if (HumGR > TA::ActiveSampleEpsilon || D.SuspRattleEnv[1] > TA::ActiveSampleEpsilon)
            {
                const float Nz = Rng.NextSigned();
                if (HumGR > TA::ActiveSampleEpsilon) SideR += D.SuspDmgHumBp[1].Tick(Nz) * HumGR;
                if (D.SuspRattleEnv[1] > TA::ActiveSampleEpsilon)
                {
                    SideR += (D.SuspRattleLowBp[1].Tick(Nz * 1.4f) * 0.72f + D.SuspRattleHighBp[1].Tick(Nz) * 0.48f) * D.SuspRattleEnv[1] * DAA::SuspRattleGain;
                    D.SuspRattleEnv[1] *= RattleDecay;
                    if (D.SuspRattleEnv[1] < TA::ActiveSampleEpsilon) D.SuspRattleEnv[1] = 0.f;
                }
            }
            TireBus.BufL[I] += SideL * TA::SidePanMain + SideR * TA::SidePanCross;
            TireBus.BufR[I] += SideR * TA::SidePanMain + SideL * TA::SidePanCross;
        }
    }

    // 6) Wet-Asphalt Dual-Band Pink Hiss + Puddle Splash/Whoosh + WHB Groove & Aquaplane Wash
    const bool bRunWetHiss   = (D.WetSprayGainL > TA::ActiveGainEpsilon || D.WetSprayGainR > TA::ActiveGainEpsilon);
    const bool bRunWetGroove = (D.WetGrooveGainL > TA::ActiveGainEpsilon || D.WetGrooveGainR > TA::ActiveGainEpsilon);
    const bool bRunAquaWash  = (D.AquaplaneWashGainL > TA::ActiveGainEpsilon || D.AquaplaneWashGainR > TA::ActiveGainEpsilon);
    const bool bRunPuddle    = (D.PuddleSplashEnvL > TA::ActiveGainEpsilon || D.PuddleSplashEnvR > TA::ActiveGainEpsilon
        || D.AxlePuddleSplashEnv[0][0] > TA::ActiveGainEpsilon || D.AxlePuddleSplashEnv[0][1] > TA::ActiveGainEpsilon
        || D.AxlePuddleSplashEnv[1][0] > TA::ActiveGainEpsilon || D.AxlePuddleSplashEnv[1][1] > TA::ActiveGainEpsilon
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
            if (FMath::Abs(GrooveHzL - D.LastWetGrooveHzL) > 8.f) { D.WetGrooveBpL.Tune(Rate, GrooveHzL, TA::WetGrooveQ); D.LastWetGrooveHzL = GrooveHzL; }
            if (FMath::Abs(GrooveHzR - D.LastWetGrooveHzR) > 8.f) { D.WetGrooveBpR.Tune(Rate, GrooveHzR, TA::WetGrooveQ); D.LastWetGrooveHzR = GrooveHzR; }
        }

        const float SplashDecay = FMath::Exp(-Dt / TA::PuddleSplashDecaySec);
        const float SplashAtkCoef = ComputeTauEnvCoef(Dt, TA::PuddleSplashAttackSec);

        for (int32 I = 0; I < Count; ++I)
        {
            const float NL = RainDsp.Rng.NextSigned();
            const float NR = RainDsp.Rng.NextSigned();

            D.WetPink0L = TS::PinkCoeff0 * D.WetPink0L + NL * TS::PinkIn0;
            D.WetPink1L = TS::PinkCoeff1 * D.WetPink1L + NL * TS::PinkIn1;
            D.WetPink2L = TS::PinkCoeff2 * D.WetPink2L + NL * TS::PinkIn2;
            const float PinkL = (D.WetPink0L + D.WetPink1L + D.WetPink2L + NL * TS::PinkWhiteMix) * TS::PinkNormGain;

            D.WetPink0R = TS::PinkCoeff0 * D.WetPink0R + NR * TS::PinkIn0;
            D.WetPink1R = TS::PinkCoeff1 * D.WetPink1R + NR * TS::PinkIn1;
            D.WetPink2R = TS::PinkCoeff2 * D.WetPink2R + NR * TS::PinkIn2;
            const float PinkR = (D.WetPink0R + D.WetPink1R + D.WetPink2R + NR * TS::PinkWhiteMix) * TS::PinkNormGain;

            float OutL = 0.f, OutR = 0.f;

            if (bRunWetHiss)
            {
                D.WetBodyHpLpL += BodyHpCoef * (PinkL - D.WetBodyHpLpL);
                D.WetBodyLpL += BodyLpCoef * ((PinkL - D.WetBodyHpLpL) - D.WetBodyLpL);
                const float SpraySrcL = TS::WetSprayPinkMix * PinkL + TS::WetSprayWhiteMix * NL;
                D.WetHpLpL += SprayHpCoef * (SpraySrcL - D.WetHpLpL);
                D.WetBandLpL += SprayLpCoef * ((SpraySrcL - D.WetHpLpL) - D.WetBandLpL);
                float HissL = (D.WetBodyLpL * TS::WetBodyGain + D.WetBandLpL * TS::WetSprayGain) * GL;

                D.WetBodyHpLpR += BodyHpCoef * (PinkR - D.WetBodyHpLpR);
                D.WetBodyLpR += BodyLpCoef * ((PinkR - D.WetBodyHpLpR) - D.WetBodyLpR);
                const float SpraySrcR = TS::WetSprayPinkMix * PinkR + TS::WetSprayWhiteMix * NR;
                D.WetHpLpR += SprayHpCoef * (SpraySrcR - D.WetHpLpR);
                D.WetBandLpR += SprayLpCoef * ((SpraySrcR - D.WetHpLpR) - D.WetBandLpR);
                float HissR = (D.WetBodyLpR * TS::WetBodyGain + D.WetBandLpR * TS::WetSprayGain) * GR;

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
                if (D.WetGrooveGainL > TA::ActiveSampleEpsilon) OutL += D.WetGrooveBpL.Tick(PinkL * 2.1f + NL * 0.25f) * D.WetGrooveGainL * TA::WetGrooveGain;
                if (D.WetGrooveGainR > TA::ActiveSampleEpsilon) OutR += D.WetGrooveBpR.Tick(PinkR * 2.1f + NR * 0.25f) * D.WetGrooveGainR * TA::WetGrooveGain;
            }

            if (bRunAquaWash)
            {
                if (D.AquaplaneWashGainL > TA::ActiveSampleEpsilon) OutL += D.AquaplaneWashBpL.Tick(PinkL * 2.3f + NL * TS::PackerPanSpread) * D.AquaplaneWashGainL * TA::AquaplaneWashGain;
                if (D.AquaplaneWashGainR > TA::ActiveSampleEpsilon) OutR += D.AquaplaneWashBpR.Tick(PinkR * 2.3f + NR * TS::PackerPanSpread) * D.AquaplaneWashGainR * TA::AquaplaneWashGain;
            }

            if (bRunPuddle)
            {
                if (D.PuddleSplashEnvL > TA::ActiveSampleEpsilon || D.PuddleWhooshL > TA::ActiveSampleEpsilon
                    || D.AxlePuddleSplashEnv[0][0] > TA::ActiveSampleEpsilon || D.AxlePuddleSplashEnv[1][0] > TA::ActiveSampleEpsilon)
                {
                    D.PuddleSplashAttackL += SplashAtkCoef * (1.f - D.PuddleSplashAttackL);
                    D.AxlePuddleSplashAtk[0][0] += SplashAtkCoef * (1.f - D.AxlePuddleSplashAtk[0][0]);
                    D.AxlePuddleSplashAtk[1][0] += SplashAtkCoef * (1.f - D.AxlePuddleSplashAtk[1][0]);
                    const float FrontSplashL = FMath::Max(D.PuddleSplashEnvL * D.PuddleSplashAttackL * 0.55f,
                        D.AxlePuddleSplashEnv[0][0] * D.AxlePuddleSplashAtk[0][0] * 0.85f);
                    const float RearSlapL = D.AxlePuddleSplashEnv[1][0] * D.AxlePuddleSplashAtk[1][0];
                    const float WhooshSigL = D.PuddleWhooshBpL.Tick(PinkL * TA::BurnoutBodyQ + NL * TS::PackerPanSpread) * (D.PuddleWhooshL * TS::PuddleWhooshShare + FrontSplashL * TS::PuddleSplashShare);
                    const float BurstSigL = D.PuddleSplashBpL.Tick(NL * TS::SurfWetFallbackMin + PinkL * TS::ShearL3Weight) * (FrontSplashL * TS::PuddleBurstShare);
                    const float FloorSlapL = (RearSlapL > TA::ActiveSampleEpsilon)
                        ? (D.RearPuddleFloorBp[0].Tick(PinkL * 2.4f + NL * 0.45f) * RearSlapL * 0.58f) : 0.f;
                    OutL += FastTanh((WhooshSigL + BurstSigL + FloorSlapL) * TS::BurnoutDriveScale) * TS::PuddleMasterScale;
                    D.PuddleSplashEnvL *= SplashDecay;
                    if (D.PuddleSplashEnvL < TA::ActiveSampleEpsilon) { D.PuddleSplashEnvL = 0.f; D.PuddleSplashAttackL = 0.f; }
                    D.AxlePuddleSplashEnv[0][0] *= SplashDecay;
                    if (D.AxlePuddleSplashEnv[0][0] < TA::ActiveSampleEpsilon) { D.AxlePuddleSplashEnv[0][0] = 0.f; D.AxlePuddleSplashAtk[0][0] = 0.f; }
                    D.AxlePuddleSplashEnv[1][0] *= SplashDecay;
                    if (D.AxlePuddleSplashEnv[1][0] < TA::ActiveSampleEpsilon) { D.AxlePuddleSplashEnv[1][0] = 0.f; D.AxlePuddleSplashAtk[1][0] = 0.f; }
                }
                if (D.PuddleSplashEnvR > TA::ActiveSampleEpsilon || D.PuddleWhooshR > TA::ActiveSampleEpsilon
                    || D.AxlePuddleSplashEnv[0][1] > TA::ActiveSampleEpsilon || D.AxlePuddleSplashEnv[1][1] > TA::ActiveSampleEpsilon)
                {
                    D.PuddleSplashAttackR += SplashAtkCoef * (1.f - D.PuddleSplashAttackR);
                    D.AxlePuddleSplashAtk[0][1] += SplashAtkCoef * (1.f - D.AxlePuddleSplashAtk[0][1]);
                    D.AxlePuddleSplashAtk[1][1] += SplashAtkCoef * (1.f - D.AxlePuddleSplashAtk[1][1]);
                    const float FrontSplashR = FMath::Max(D.PuddleSplashEnvR * D.PuddleSplashAttackR * 0.55f,
                        D.AxlePuddleSplashEnv[0][1] * D.AxlePuddleSplashAtk[0][1] * 0.85f);
                    const float RearSlapR = D.AxlePuddleSplashEnv[1][1] * D.AxlePuddleSplashAtk[1][1];
                    const float WhooshSigR = D.PuddleWhooshBpR.Tick(PinkR * TA::BurnoutBodyQ + NR * TS::PackerPanSpread) * (D.PuddleWhooshR * TS::PuddleWhooshShare + FrontSplashR * TS::PuddleSplashShare);
                    const float BurstSigR = D.PuddleSplashBpR.Tick(NR * TS::SurfWetFallbackMin + PinkR * TS::ShearL3Weight) * (FrontSplashR * TS::PuddleBurstShare);
                    const float FloorSlapR = (RearSlapR > TA::ActiveSampleEpsilon)
                        ? (D.RearPuddleFloorBp[1].Tick(PinkR * 2.4f + NR * 0.45f) * RearSlapR * 0.58f) : 0.f;
                    OutR += FastTanh((WhooshSigR + BurstSigR + FloorSlapR) * TS::BurnoutDriveScale) * TS::PuddleMasterScale;
                    D.PuddleSplashEnvR *= SplashDecay;
                    if (D.PuddleSplashEnvR < TA::ActiveSampleEpsilon) { D.PuddleSplashEnvR = 0.f; D.PuddleSplashAttackR = 0.f; }
                    D.AxlePuddleSplashEnv[0][1] *= SplashDecay;
                    if (D.AxlePuddleSplashEnv[0][1] < TA::ActiveSampleEpsilon) { D.AxlePuddleSplashEnv[0][1] = 0.f; D.AxlePuddleSplashAtk[0][1] = 0.f; }
                    D.AxlePuddleSplashEnv[1][1] *= SplashDecay;
                    if (D.AxlePuddleSplashEnv[1][1] < TA::ActiveSampleEpsilon) { D.AxlePuddleSplashEnv[1][1] = 0.f; D.AxlePuddleSplashAtk[1][1] = 0.f; }
                }
            }

            TireBus.BufL[I] += OutL * TA::WetPanMain + OutR * TA::WetPanCross;
            TireBus.BufR[I] += OutR * TA::WetPanMain + OutL * TA::WetPanCross;
        }
    }

    // 7) Perspective Conduction Matrix (Chase vs Hood/Cockpit)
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

    // 8) Cellasto Packer 42-95 Hz Monocoque Thud & High-Speed Damper Valve Hiss
    {
        const bool bRunPacker = (D.PackerThudEnv[0] > 1e-4f || D.PackerThudEnv[1] > 1e-4f
            || D.PackerThudSustain[0] > 0.01f || D.PackerThudSustain[1] > 0.01f);
        const bool bRunDamper = (D.DamperHissEnvL > 0.002f || D.DamperHissEnvR > 0.002f);
        if (bRunPacker || bRunDamper)
        {
            FAudioBusStrip& ImpBus = Mixer.Bus(EAudioBus::ImpactsAndScrapes);
            const float HoodConduct = 1.f + SA::PackerHoodConductBoost * HoodPersp;
            const float PackerDecay = FMath::Exp(-Dt / SA::PackerImpulseDecaySec);
            const float DamperGainL = D.DamperHissEnvL * SA::DamperValveGain * FMath::Lerp(1.f, 1.35f, HoodPersp);
            const float DamperGainR = D.DamperHissEnvR * SA::DamperValveGain * FMath::Lerp(1.f, 1.35f, HoodPersp);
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
                        const float Drive0 = D.PackerThudEnv[0] * SA::PackerMasterGain + D.PackerThudSustain[0] * SA::PackerSustainGain;
                        const float Body0 = D.PackerBodyBp[0].Tick(Nz * 2.4f) * 1.35f + D.PackerHarmBp[0].Tick(Nz * 1.6f) * 0.48f;
                        const float Sig0 = FastTanh(Body0 * 1.3f) * Drive0 * HoodConduct;
                        OutL += Sig0 * PanL0; OutR += Sig0 * PanR0;
                        D.PackerThudEnv[0] *= PackerDecay;
                        if (D.PackerThudEnv[0] < 1e-4f) D.PackerThudEnv[0] = 0.f;
                    }
                    if (D.PackerThudEnv[1] > 1e-4f || D.PackerThudSustain[1] > 0.01f)
                    {
                        const float Nz = Rng.NextSigned();
                        const float Drive1 = D.PackerThudEnv[1] * SA::PackerMasterGain + D.PackerThudSustain[1] * SA::PackerSustainGain;
                        const float Body1 = D.PackerBodyBp[1].Tick(Nz * 2.4f) * 1.40f + D.PackerHarmBp[1].Tick(Nz * 1.6f) * 0.45f;
                        const float Sig1 = FastTanh(Body1 * 1.3f) * Drive1 * HoodConduct;
                        OutL += Sig1 * PanL1; OutR += Sig1 * PanR1;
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

    // 9) Delegate Brakes & ABS layers cleanly to TourAudioBrakes.cpp
    BrakeTargets.HoodPersp = HoodPersp;
    RenderBrakesSubBlock(Count, BrakeTargets);
}
}
