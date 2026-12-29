#include "TourHaptics.h"

namespace TourHaptics
{
namespace
{
inline double FiniteOr(double V, double Fallback = 0.0)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

inline double NonNeg(double V)
{
    return FMath::Max(0.0, FiniteOr(V, 0.0));
}

inline double UnitClamp(double V)
{
    return FMath::Clamp(FiniteOr(V, 0.0), 0.0, 1.0);
}

inline double Smooth01(double Lo, double Hi, double X)
{
    const double Val = FiniteOr(X, Lo);
    if (Hi <= Lo + 1e-12)
    {
        return Val >= Hi ? 1.0 : 0.0;
    }
    const double U = FMath::Clamp((Val - Lo) / (Hi - Lo), 0.0, 1.0);
    return U * U * (3.0 - 2.0 * U);
}

inline double WrapPhase(double PhaseRad)
{
    constexpr double TwoPi = UE_DOUBLE_TWO_PI;
    if (!FMath::IsFinite(PhaseRad))
    {
        return 0.0;
    }
    double P = FMath::Fmod(PhaseRad, TwoPi);
    if (P < 0.0)
    {
        P += TwoPi;
    }
    return P;
}

inline double SmoothAsymmetric(double Current, double Target, double Dt, double AttackTauS, double ReleaseTauS)
{
    const double Cur = UnitClamp(Current);
    const double Tgt = UnitClamp(Target);
    if (!(Dt > 0.0))
    {
        return Tgt;
    }
    const double Tau = (Tgt >= Cur)
        ? FMath::Max(1e-5, FiniteOr(AttackTauS, Defaults::AttackTauS))
        : FMath::Max(1e-5, FiniteOr(ReleaseTauS, Defaults::ReleaseTauS));
    const double Alpha = 1.0 - FMath::Exp(-Dt / Tau);
    return UnitClamp(Cur + (Tgt - Cur) * Alpha);
}

struct FScrapeMaterialProfile
{
    double HeavyMaxAmp = Defaults::ScrapeArmcoHeavyMaxAmp;
    double LightMaxAmp = Defaults::ScrapeArmcoLightMaxAmp;
    double CarrierHz = Defaults::ScrapeArmcoFreqHz;
};

inline FScrapeMaterialProfile SelectScrapeMaterialProfile(uint8 MaterialByte)
{
    using TourCollisionModel::ECollisionSurface;
    FScrapeMaterialProfile Profile;
    switch (static_cast<ECollisionSurface>(MaterialByte))
    {
    case ECollisionSurface::ConcreteWall:
        Profile.HeavyMaxAmp = Defaults::ScrapeConcreteHeavyMaxAmp;
        Profile.LightMaxAmp = Defaults::ScrapeConcreteLightMaxAmp;
        Profile.CarrierHz = Defaults::ScrapeConcreteFreqHz;
        break;
    case ECollisionSurface::CarChassis:
        Profile.HeavyMaxAmp = Defaults::ScrapeCarChassisHeavyMaxAmp;
        Profile.LightMaxAmp = Defaults::ScrapeCarChassisLightMaxAmp;
        Profile.CarrierHz = Defaults::ScrapeCarChassisFreqHz;
        break;
    case ECollisionSurface::TyreBarrier:
        Profile.HeavyMaxAmp = Defaults::ScrapeTyreHeavyMaxAmp;
        Profile.LightMaxAmp = Defaults::ScrapeTyreLightMaxAmp;
        Profile.CarrierHz = Defaults::ScrapeTyreFreqHz;
        break;
    case ECollisionSurface::ArmcoBarrier:
    default:
        Profile.HeavyMaxAmp = Defaults::ScrapeArmcoHeavyMaxAmp;
        Profile.LightMaxAmp = Defaults::ScrapeArmcoLightMaxAmp;
        Profile.CarrierHz = Defaults::ScrapeArmcoFreqHz;
        break;
    }
    return Profile;
}
} // namespace

void ComputeCollisionSideWeights(double LocalPointYM, double& OutLeftWeight, double& OutRightWeight)
{
    const double SafeY = FiniteOr(LocalPointYM, 0.0);
    const double AbsY = FMath::Abs(SafeY);
    double SideBias = 0.0;
    if (AbsY > Defaults::CollisionCenterDeadbandYM)
    {
        const double SideMag = Smooth01(Defaults::CollisionCenterDeadbandYM, Defaults::CollisionFullSideYM, AbsY);
        SideBias = (SafeY > 0.0) ? SideMag : -SideMag;
    }
    const double HalfDiff = 0.5 * (Defaults::CollisionSidePrimaryShare - Defaults::CollisionSideOppositeShare);
    const double LeftShare = 0.5 - HalfDiff * SideBias;
    const double RightShare = 0.5 + HalfDiff * SideBias;
    const double InvPrimary = 1.0 / Defaults::CollisionSidePrimaryShare;
    OutLeftWeight = UnitClamp(LeftShare * InvPrimary);
    OutRightWeight = UnitClamp(RightShare * InvPrimary);
}

FHapticsOutput Step(const FHapticsInput& In, double Dt,
    const FHapticsConfig& Cfg, FHapticsState& State)
{
    FHapticsOutput Out;

    const double SafeDt = (FMath::IsFinite(Dt) && Dt > 0.0) ? Dt : 0.0;
    const double MasterGain = FMath::Clamp(FiniteOr(Cfg.MasterGain, 0.0), 0.0, Defaults::MaxMasterGain);

    // Sanitize per-wheel telemetry up front so state history never stores NaNs.
    double LoadN[4] = {};
    double SlipAngleRad[4] = {};
    double SlipMeas[4] = {};
    double HeightRangeM[4] = {};
    double KerbFrac[4] = {};
    double GravelFrac[4] = {};
    double GrassFrac[4] = {};
    double AbsDuty[4] = {};
    double WheelBurnout[4] = {};
    double WheelDrift[4] = {};
    double WheelLockup[4] = {};
    double WheelGravelDust[4] = {};
    double WheelVSlipLon[4] = {};
    double WheelOmega[4] = {};
    double WheelWaterDepthMm[4] = {};
    double WheelHydroplane[4] = {};
    double WheelFlatspot[4] = {};
    double WheelModalRms[4] = {};
    for (int32 I = 0; I < 4; ++I)
    {
        LoadN[I] = NonNeg(In.WheelLoadN[I]);
        SlipAngleRad[I] = FMath::Abs(FiniteOr(In.WheelSlipAngleRad[I], 0.0));
        SlipMeas[I] = FiniteOr(In.WheelSlipMeasured[I], 0.0);
        HeightRangeM[I] = NonNeg(In.WheelHeightRangeM[I]);
        KerbFrac[I] = UnitClamp(In.WheelKerbFraction[I]);
        GravelFrac[I] = UnitClamp(In.WheelGravelFraction[I]);
        GrassFrac[I] = UnitClamp(In.WheelGrassFraction[I]);
        AbsDuty[I] = UnitClamp(In.WheelAbsDuty[I]);
        WheelBurnout[I] = UnitClamp(In.WheelBurnout[I]);
        WheelDrift[I] = UnitClamp(In.WheelDrift[I]);
        WheelLockup[I] = UnitClamp(In.WheelLockup[I]);
        WheelGravelDust[I] = UnitClamp(In.WheelGravelDust[I]);
        WheelVSlipLon[I] = FiniteOr(In.WheelVSlipLonMps[I], 0.0);
        WheelOmega[I] = FMath::Abs(FiniteOr(In.WheelOmegaRad[I], 0.0));
        WheelWaterDepthMm[I] = NonNeg(In.WheelWaterDepthMm[I]);
        WheelHydroplane[I] = UnitClamp(In.WheelHydroplane[I]);
        WheelFlatspot[I] = UnitClamp(In.WheelFlatspot[I]);
        WheelModalRms[I] = UnitClamp(In.WheelModalRms[I]);
    }

    if (!State.bInitialized)
    {
        for (int32 I = 0; I < 4; ++I)
        {
            State.PrevLoadN[I] = LoadN[I];
            State.PrevAbsCycles[I] = In.WheelAbsCycles[I];
        }
        State.bInitialized = true;
    }

    // Automatic silence gate: immediately mute and clear smoothing state when
    // disabled, zero-gain, headless, menu, paused, AI, or unfocused.
    if (!Cfg.bEnabled || In.bSuppressOutput || MasterGain <= Defaults::MinActiveGain)
    {
        State.SmoothLL = 0.0;
        State.SmoothLS = 0.0;
        State.SmoothRL = 0.0;
        State.SmoothRS = 0.0;
        State.HitEnvelope = 0.0;
        State.CollisionPunchEnv[0] = State.CollisionPunchEnv[1] = 0.0;
        State.CollisionTailEnv[0] = State.CollisionTailEnv[1] = 0.0;
        State.ScrapeHeavyEnv[0] = State.ScrapeHeavyEnv[1] = 0.0;
        State.ScrapeLightEnv[0] = State.ScrapeLightEnv[1] = 0.0;
        State.PuddlePhaseRad = 0.0;
        for (int32 I = 0; I < 4; ++I)
        {
            State.FlatspotPhaseRad[I] = 0.0;
            State.PrevLoadN[I] = LoadN[I];
            State.PrevAbsCycles[I] = In.WheelAbsCycles[I];
        }
        return Out;
    }

    const double SpeedMps = FMath::Abs(FiniteOr(In.SpeedMps, 0.0));
    const int32 Contacts = FMath::Clamp(In.Contacts, 0, 4);
    const double PeakSlipRad = FMath::Max(Defaults::MinPeakSlipAngleRad,
        FiniteOr(In.PeakSlipAngleRad, Defaults::DefaultPeakSlipAngleRad));

    // Advance deterministic oscillator clocks & phases.
    State.ClockS = FiniteOr(State.ClockS, 0.0) + SafeDt;
    const double PitchM = FMath::Max(0.10, FiniteOr(Cfg.KerbBlockPitchM, Defaults::KerbBlockPitchM));
    const double KerbMinHz = FMath::Max(1.0, FiniteOr(Cfg.KerbCarrierMinHz, Defaults::KerbCarrierMinHz));
    const double KerbMaxHz = FMath::Max(KerbMinHz, FiniteOr(Cfg.KerbCarrierMaxHz, Defaults::KerbCarrierMaxHz));
    const double KerbHz = FMath::Clamp(SpeedMps / PitchM, KerbMinHz, KerbMaxHz);
    State.KerbPhaseRad = WrapPhase(State.KerbPhaseRad + UE_DOUBLE_TWO_PI * KerbHz * SafeDt);

    const double MeanAbsDuty = 0.25 * (AbsDuty[0] + AbsDuty[1] + AbsDuty[2] + AbsDuty[3]);
    const double AbsFreqHz = FMath::Max(1.0, FiniteOr(Cfg.AbsBaseHz, Defaults::AbsBaseHz))
        + FMath::Max(0.0, FiniteOr(Cfg.AbsSpanHz, Defaults::AbsSpanHz))
        * FMath::Clamp(MeanAbsDuty, Defaults::AbsDutyMin, 1.0);
    State.AbsPhaseRad = WrapPhase(State.AbsPhaseRad + UE_DOUBLE_TWO_PI * AbsFreqHz * SafeDt);

    const double GravelHeavyHz = FMath::Max(1.0, FiniteOr(Cfg.GravelHeavyFreqHz, Defaults::GravelHeavyFreqHz));
    const double GravelLightHz = FMath::Max(1.0, FiniteOr(Cfg.GravelLightFreqHz, Defaults::GravelLightFreqHz));
    State.GravelHeavyPhaseRad = WrapPhase(State.GravelHeavyPhaseRad + UE_DOUBLE_TWO_PI * GravelHeavyHz * SafeDt);
    State.GravelLightPhaseRad = WrapPhase(State.GravelLightPhaseRad + UE_DOUBLE_TWO_PI * GravelLightHz * SafeDt);

    const double MaxWheelOmegaRadS = FMath::Max(FMath::Max(WheelOmega[0], WheelOmega[1]), FMath::Max(WheelOmega[2], WheelOmega[3]));
    const double BurnoutFreqFrac = FMath::Clamp(MaxWheelOmegaRadS / FMath::Max(1.0, Defaults::BurnoutOmegaFullRadS), 0.0, 1.0);
    const double BurnoutHz = FMath::Lerp(Defaults::BurnoutCarrierMinHz, Defaults::BurnoutCarrierMaxHz, BurnoutFreqFrac);
    State.BurnoutPhaseRad = WrapPhase(State.BurnoutPhaseRad + UE_DOUBLE_TWO_PI * BurnoutHz * SafeDt);

    // -------------------------------------------------------------------------
    // 1. Heavy Low-Frequency Layer (LeftLarge, RightLarge)
    // -------------------------------------------------------------------------

    // 1a. Kerb impact & step rumble (16-28 Hz rhythmic carrier, L/R spatial split).
    const double KerbSpeedGate = Smooth01(Cfg.KerbSpeedOnsetMps, Cfg.KerbSpeedFullMps, SpeedMps);
    const double KerbForceNorm = Smooth01(Cfg.KerbForceOnsetN, Cfg.KerbForceFullN,
        FMath::Abs(FiniteOr(In.KerbVerticalForceN, 0.0)));

    double SideRelief[2] = {0.0, 0.0};    // 0 = Left (FL, RL), 1 = Right (FR, RR)
    double SideLoadSpike[2] = {0.0, 0.0};
    double SideKerbSum[2] = {0.0, 0.0};
    const double InvDt = (SafeDt > 1e-6) ? (1.0 / SafeDt) : 0.0;

    for (int32 I = 0; I < 4; ++I)
    {
        const int32 Side = (I & 1); // 0,2 -> Left(0); 1,3 -> Right(1)
        const double HNorm = Smooth01(Cfg.KerbHeightOnsetM, Cfg.KerbHeightFullM, HeightRangeM[I]);
        SideRelief[Side] = FMath::Max(SideRelief[Side], KerbFrac[I] * HNorm);
        SideKerbSum[Side] += KerbFrac[I];

        const double LoadRateNPerS = FMath::Abs(LoadN[I] - State.PrevLoadN[I]) * InvDt;
        const double Spike = Smooth01(Cfg.LoadRateOnsetNPerS, Cfg.LoadRateFullNPerS, LoadRateNPerS);
        SideLoadSpike[Side] = FMath::Max(SideLoadSpike[Side], Spike);
    }

    const double TotalKerbSum = SideKerbSum[0] + SideKerbSum[1];
    double SideForceWeight[2] = {1.0, 1.0};
    if (TotalKerbSum > 1e-4)
    {
        SideForceWeight[0] = (SideKerbSum[0] > 1e-4) ? 1.0 : 0.0;
        SideForceWeight[1] = (SideKerbSum[1] > 1e-4) ? 1.0 : 0.0;
    }

    const double KerbCarrier = Defaults::KerbCarrierBase + Defaults::KerbCarrierMod * FMath::Sin(State.KerbPhaseRad);
    const double KerbCap = UnitClamp(Cfg.KerbMaxAmp);
    double KerbSide[2] = {0.0, 0.0};
    for (int32 Side = 0; Side < 2; ++Side)
    {
        const double ReliefTerm = FMath::Max(SideRelief[Side],
            Defaults::KerbForceWeight * KerbForceNorm * SideForceWeight[Side]);
        const double RawKerb = FMath::Min(KerbCap,
            (Defaults::KerbReliefGain * ReliefTerm + Defaults::KerbLoadRateWeight * SideLoadSpike[Side]) * KerbSpeedGate);
        KerbSide[Side] = FMath::Min(KerbCap, RawKerb * KerbCarrier);
    }

    // 1b. TC / rear wheelspin rumble (18 Hz symmetric) + standstill-aware burnout rumble (18-26 Hz).
    const double MaxPosVSlipLon = FMath::Max(FMath::Max(NonNeg(WheelVSlipLon[0]), NonNeg(WheelVSlipLon[1])),
        FMath::Max(NonNeg(WheelVSlipLon[2]), NonNeg(WheelVSlipLon[3])));
    const double EffSpinSpeed = FMath::Max(SpeedMps, MaxPosVSlipLon);
    double TcRumble = 0.0;
    if (EffSpinSpeed > Defaults::TcMinSpeedMps)
    {
        const double DriveCut = NonNeg(In.AssistDriveCut);
        const double RearSpin = FMath::Max(NonNeg(SlipMeas[2]), NonNeg(SlipMeas[3]));
        const bool bTriggered = In.bTcActive || (DriveCut > Cfg.TcCutOnset) || (RearSpin > Cfg.SpinSlipOnset);
        if (bTriggered)
        {
            const double CutEnv = Smooth01(Cfg.TcCutOnset, Cfg.TcCutFull, DriveCut);
            const double SpinEnv = Smooth01(Cfg.SpinSlipOnset, Cfg.SpinSlipFull, RearSpin);
            const double TcEnv = FMath::Max(CutEnv, SpinEnv);
            const double TcHz = FMath::Max(1.0, FiniteOr(Cfg.TcRumbleHz, Defaults::TcRumbleHz));
            const double TcCarrier = Defaults::TcCarrierBase
                + Defaults::TcCarrierMod * FMath::Sin(UE_DOUBLE_TWO_PI * TcHz * State.ClockS);
            TcRumble = UnitClamp(Cfg.TcMaxAmp) * TcEnv * TcCarrier;
        }
    }

    double BurnoutSide[2] = {0.0, 0.0};
    const double MaxBurnout = FMath::Max(FMath::Max(WheelBurnout[0], WheelBurnout[1]),
        FMath::Max(WheelBurnout[2], WheelBurnout[3]));
    if (MaxBurnout > 1e-4 && (EffSpinSpeed > Defaults::BurnoutMinEffSpeedMps || MaxPosVSlipLon <= 1e-6))
    {
        const double LeftBurn = FMath::Max(WheelBurnout[2], Defaults::BurnoutFrontAwdWeight * WheelBurnout[0]);
        const double RightBurn = FMath::Max(WheelBurnout[3], Defaults::BurnoutFrontAwdWeight * WheelBurnout[1]);
        const double BurnCarrier = Defaults::BurnoutCarrierBase
            + Defaults::BurnoutCarrierMod * FMath::Sin(State.BurnoutPhaseRad);
        BurnoutSide[0] = UnitClamp(Defaults::BurnoutMaxAmp
            * (Defaults::BurnoutSameSideWeight * LeftBurn + Defaults::BurnoutCrossSideWeight * RightBurn) * BurnCarrier);
        BurnoutSide[1] = UnitClamp(Defaults::BurnoutMaxAmp
            * (Defaults::BurnoutSameSideWeight * RightBurn + Defaults::BurnoutCrossSideWeight * LeftBurn) * BurnCarrier);
    }

    // 1b2. Asymmetric rear-oversteer drift slide cue on heavy motors (RL->LeftLarge, RR->RightLarge).
    double RearDriftSide[2] = {0.0, 0.0};
    if (WheelDrift[2] > 1e-4 || WheelDrift[3] > 1e-4)
    {
        const double RearLoadSum = LoadN[2] + LoadN[3];
        double SideWeightL = 1.0;
        double SideWeightR = 1.0;
        if (RearLoadSum > 100.0)
        {
            const double ShareL = LoadN[2] / RearLoadSum;
            const double ShareR = LoadN[3] / RearLoadSum;
            const double MaxShare = FMath::Max(0.5, FMath::Max(ShareL, ShareR));
            SideWeightL = ShareL / MaxShare;
            SideWeightR = ShareR / MaxShare;
        }
        const double BaseL = UnitClamp(WheelDrift[2] * SideWeightL);
        const double BaseR = UnitClamp(WheelDrift[3] * SideWeightR);
        const double DriftCarrier = Defaults::RearDriftCarrierBase
            + Defaults::RearDriftCarrierMod * FMath::Sin(UE_DOUBLE_TWO_PI * Defaults::RearDriftCarrierHz * State.ClockS);
        RearDriftSide[0] = UnitClamp(Defaults::RearDriftMaxAmp
            * (Defaults::RearDriftSameSideWeight * BaseL + Defaults::RearDriftCrossSideWeight * BaseR) * DriftCarrier);
        RearDriftSide[1] = UnitClamp(Defaults::RearDriftMaxAmp
            * (Defaults::RearDriftSameSideWeight * BaseR + Defaults::RearDriftCrossSideWeight * BaseL) * DriftCarrier);
    }

    // 1c. Floor bottoming & barrier impact decay.
    const double FloorHeavy = UnitClamp(Cfg.FloorMaxAmp)
        * Smooth01(Cfg.FloorOnsetN, Cfg.FloorFullN, NonNeg(In.FloorVerticalForceN));

    const double HitTau = FMath::Max(1e-4, FiniteOr(Cfg.HitDecayTauS, Defaults::HitDecayTauS));
    State.HitEnvelope = UnitClamp(State.HitEnvelope) * FMath::Exp(-SafeDt / HitTau);
    const double HitAdd = Smooth01(Cfg.HitDeltaVOnsetMps, Cfg.HitDeltaVFullMps, NonNeg(In.ImpactDeltaVMps));
    if (HitAdd > 0.0)
    {
        State.HitEnvelope = UnitClamp(State.HitEnvelope + HitAdd);
    }
    const double HitHeavy = State.HitEnvelope;

    // 1c2. Wave 2A: Directional L/R two-stage collision thud (0.45 m/s onset, 75%/25% L/R bias,
    // 50%/50% center symmetry, mass-scaled settle tail) + continuous surface scrape channel.
    // Executes strictly 0 modulation when no collision event or residual envelope is active
    // (100% bit-identical non-collision driving haptics).
    double CollisionHeavySide[2] = {0.0, 0.0};
    double CollisionScrapeLightSide[2] = {0.0, 0.0};
    const bool bHasCollisionState =
        State.CollisionPunchEnv[0] > 0.0 || State.CollisionPunchEnv[1] > 0.0 ||
        State.CollisionTailEnv[0] > 0.0  || State.CollisionTailEnv[1] > 0.0 ||
        State.ScrapeHeavyEnv[0] > 0.0    || State.ScrapeHeavyEnv[1] > 0.0 ||
        State.ScrapeLightEnv[0] > 0.0    || State.ScrapeLightEnv[1] > 0.0;
    if (In.CollisionEvent.bValid || bHasCollisionState)
    {
        const double PunchTauS = FMath::Max(1e-4, FiniteOr(Cfg.CollisionPunchTauS, Defaults::CollisionPunchTauS));
        const double ActiveTailTauS = FMath::Max(1e-4, FiniteOr(State.CollisionTailTauS, Defaults::CollisionTailTauS));
        const double PunchDecay = (SafeDt > 0.0) ? FMath::Exp(-SafeDt / PunchTauS) : 1.0;
        const double TailDecay = (SafeDt > 0.0) ? FMath::Exp(-SafeDt / ActiveTailTauS) : 1.0;

        for (int32 Side = 0; Side < 2; ++Side)
        {
            State.CollisionPunchEnv[Side] = UnitClamp(State.CollisionPunchEnv[Side]) * PunchDecay;
            State.CollisionTailEnv[Side] = UnitClamp(State.CollisionTailEnv[Side]) * TailDecay;
            if (State.CollisionPunchEnv[Side] < Defaults::CollisionEnvCutoff) State.CollisionPunchEnv[Side] = 0.0;
            if (State.CollisionTailEnv[Side] < Defaults::CollisionEnvCutoff) State.CollisionTailEnv[Side] = 0.0;
        }

        double TargetScrapeHeavy[2] = {0.0, 0.0};
        double TargetScrapeLight[2] = {0.0, 0.0};
        if (In.CollisionEvent.bValid)
        {
            double SideWeight[2] = {0.0, 0.0};
            ComputeCollisionSideWeights(In.CollisionEvent.LocalPointM.Y, SideWeight[0], SideWeight[1]);

            const double ClosingVnMps = NonNeg(In.CollisionEvent.ClosingVnMps);
            const double OnsetVnMps = FMath::Max(0.0, FiniteOr(Cfg.CollisionOnsetVnMps, Defaults::CollisionOnsetVnMps));
            const double FullVnMps = FMath::Max(OnsetVnMps + 1e-3, FiniteOr(Cfg.CollisionFullVnMps, Defaults::CollisionFullVnMps));

            // Two-stage impact thud strictly gated at normal impact onset floor (0.45 m/s).
            if (ClosingVnMps >= OnsetVnMps)
            {
                const double DvX = FiniteOr(In.CollisionEvent.LocalDeltaVMps.X, 0.0);
                const double DvY = FiniteOr(In.CollisionEvent.LocalDeltaVMps.Y, 0.0);
                const double DvZ = FiniteOr(In.CollisionEvent.LocalDeltaVMps.Z, 0.0);
                const double DeltaVSpeedMps = FMath::Sqrt(DvX * DvX + DvY * DvY + DvZ * DvZ);
                const double EffectiveSpeedMps = FMath::Max(ClosingVnMps, DeltaVSpeedMps);

                const double SpeedU = FMath::Clamp((EffectiveSpeedMps - OnsetVnMps) / (FullVnMps - OnsetVnMps), 0.0, 1.0);
                const double BaseStrength = Defaults::CollisionMinOnsetAmp
                    + (1.0 - Defaults::CollisionMinOnsetAmp) * FMath::Pow(SpeedU, Defaults::CollisionSpeedExponent);

                const double SafeMassKg = (FMath::IsFinite(In.VehicleMassKg) && In.VehicleMassKg > 0.0)
                    ? In.VehicleMassKg : Defaults::ReferenceVehicleMassKg;
                const double MassWeight = FMath::Clamp(
                    SafeMassKg / Defaults::ReferenceVehicleMassKg,
                    Defaults::MinVehicleMassWeight,
                    Defaults::MaxVehicleMassWeight);

                const double PunchAmp = UnitClamp(BaseStrength * FMath::Lerp(1.0, MassWeight, Defaults::CollisionPunchMassScaleBlend));
                const double TailAmp = UnitClamp(BaseStrength * MassWeight);
                const double BaseTailTauS = FMath::Max(1e-4, FiniteOr(Cfg.CollisionTailTauS, Defaults::CollisionTailTauS));
                State.CollisionTailTauS = BaseTailTauS * FMath::Lerp(1.0, MassWeight, Defaults::CollisionTailTauMassScaleBlend);

                for (int32 Side = 0; Side < 2; ++Side)
                {
                    State.CollisionPunchEnv[Side] = FMath::Max(State.CollisionPunchEnv[Side], UnitClamp(PunchAmp * SideWeight[Side]));
                    State.CollisionTailEnv[Side] = FMath::Max(State.CollisionTailEnv[Side], UnitClamp(TailAmp * SideWeight[Side]));
                }
            }

            // Continuous wall/chassis scrape rumble modulated by tangential slide speed & surface material.
            const double TangentialVtMps = NonNeg(In.CollisionEvent.TangentialVtMps);
            const double ScrapeOnsetMps = FMath::Max(0.0, FiniteOr(Cfg.CollisionScrapeOnsetVtMps, Defaults::CollisionScrapeOnsetVtMps));
            const double ScrapeFullMps = FMath::Max(ScrapeOnsetMps + 1e-3, FiniteOr(Cfg.CollisionScrapeFullVtMps, Defaults::CollisionScrapeFullVtMps));
            if (TangentialVtMps >= ScrapeOnsetMps)
            {
                const double ScrapeU = FMath::Clamp((TangentialVtMps - ScrapeOnsetMps) / (ScrapeFullMps - ScrapeOnsetMps), 0.0, 1.0);
                const double ScrapeSpeedEnv = Defaults::CollisionScrapeMinOnsetAmp
                    + (1.0 - Defaults::CollisionScrapeMinOnsetAmp) * FMath::Pow(ScrapeU, Defaults::CollisionScrapeSpeedExponent);
                const FScrapeMaterialProfile Mat = SelectScrapeMaterialProfile(In.CollisionEvent.Material);
                State.ScrapeCarrierHz = Mat.CarrierHz;
                for (int32 Side = 0; Side < 2; ++Side)
                {
                    TargetScrapeHeavy[Side] = UnitClamp(Mat.HeavyMaxAmp * ScrapeSpeedEnv * SideWeight[Side]);
                    TargetScrapeLight[Side] = UnitClamp(Mat.LightMaxAmp * ScrapeSpeedEnv * SideWeight[Side]);
                }
            }
        }

        const double ScrapeAtkTau = FMath::Max(1e-4, FiniteOr(Cfg.CollisionScrapeAttackTauS, Defaults::CollisionScrapeAttackTauS));
        const double ScrapeDecTau = FMath::Max(1e-4, FiniteOr(Cfg.CollisionScrapeDecayTauS, Defaults::CollisionScrapeDecayTauS));
        for (int32 Side = 0; Side < 2; ++Side)
        {
            State.ScrapeHeavyEnv[Side] = SmoothAsymmetric(State.ScrapeHeavyEnv[Side], TargetScrapeHeavy[Side], SafeDt, ScrapeAtkTau, ScrapeDecTau);
            State.ScrapeLightEnv[Side] = SmoothAsymmetric(State.ScrapeLightEnv[Side], TargetScrapeLight[Side], SafeDt, ScrapeAtkTau, ScrapeDecTau);
            if (TargetScrapeHeavy[Side] == 0.0 && State.ScrapeHeavyEnv[Side] < Defaults::CollisionEnvCutoff) State.ScrapeHeavyEnv[Side] = 0.0;
            if (TargetScrapeLight[Side] == 0.0 && State.ScrapeLightEnv[Side] < Defaults::CollisionEnvCutoff) State.ScrapeLightEnv[Side] = 0.0;
        }

        const bool bAnyScrapeActive =
            State.ScrapeHeavyEnv[0] > 0.0 || State.ScrapeHeavyEnv[1] > 0.0 ||
            State.ScrapeLightEnv[0] > 0.0 || State.ScrapeLightEnv[1] > 0.0;
        double ScrapeCarrier = Defaults::CollisionScrapeCarrierBase;
        if (bAnyScrapeActive)
        {
            const double ScrapeHz = FMath::Max(1.0, FiniteOr(State.ScrapeCarrierHz, Defaults::ScrapeArmcoFreqHz));
            State.ScrapePhaseRad = WrapPhase(State.ScrapePhaseRad + UE_DOUBLE_TWO_PI * ScrapeHz * SafeDt);
            ScrapeCarrier = Defaults::CollisionScrapeCarrierBase
                + Defaults::CollisionScrapeCarrierMod * FMath::Sin(State.ScrapePhaseRad);
        }

        for (int32 Side = 0; Side < 2; ++Side)
        {
            const double Thud = UnitClamp(
                Defaults::CollisionPunchMixShare * State.CollisionPunchEnv[Side]
                + Defaults::CollisionTailMixShare * State.CollisionTailEnv[Side]);
            const double ScrapeH = UnitClamp(State.ScrapeHeavyEnv[Side] * ScrapeCarrier);
            CollisionHeavySide[Side] = FMath::Max(Thud, ScrapeH);
            CollisionScrapeLightSide[Side] = UnitClamp(State.ScrapeLightEnv[Side] * ScrapeCarrier);
        }
    }

    // 1d. Option B: FIA pea-gravel & grass verge spatially split L/R rumble,
    // aligned with unified WheelGravelDust[4] (also catches wheelspin dig-in at low speed).
    // Strictly zero when all GravelFrac, GrassFrac & WheelGravelDust == 0 (bit-identical on dry asphalt/kerbs).
    const double SideGravel[2] = { FMath::Max(GravelFrac[0], GravelFrac[2]), FMath::Max(GravelFrac[1], GravelFrac[3]) };
    const double SideGrass[2] = { FMath::Max(GrassFrac[0], GrassFrac[2]), FMath::Max(GrassFrac[1], GrassFrac[3]) };
    const double SideDust[2] = { FMath::Max(WheelGravelDust[0], WheelGravelDust[2]), FMath::Max(WheelGravelDust[1], WheelGravelDust[3]) };
    const double GravelSpeedGate = Smooth01(Cfg.GravelSpeedOnsetMps, Cfg.GravelSpeedFullMps, SpeedMps);
    const double GravelHeavyCarrier = Defaults::GravelHeavyBase
        + Defaults::GravelHeavyMod * FMath::Sin(State.GravelHeavyPhaseRad);
    const double GravelLightCarrier = Defaults::GravelLightBase
        + Defaults::GravelLightMod * FMath::Sin(State.GravelLightPhaseRad);
    double SurfaceHeavy[2] = {0.0, 0.0};
    double SurfaceLight[2] = {0.0, 0.0};
    for (int32 Side = 0; Side < 2; ++Side)
    {
        if (SideGravel[Side] > 1e-6 || SideGrass[Side] > 1e-6 || SideDust[Side] > 1e-6)
        {
            const double GravH = UnitClamp(Cfg.GravelHeavyMaxAmp) * SideGravel[Side] * GravelSpeedGate * GravelHeavyCarrier;
            const double GrassH = UnitClamp(Cfg.GrassHeavyMaxAmp) * SideGrass[Side] * GravelSpeedGate * GravelHeavyCarrier;
            const double DustH = UnitClamp(Cfg.GravelHeavyMaxAmp) * SideDust[Side] * GravelHeavyCarrier;
            SurfaceHeavy[Side] = UnitClamp(FMath::Max(FMath::Max(GravH, GrassH), DustH));

            const double GravL = UnitClamp(Cfg.GravelLightMaxAmp) * SideGravel[Side] * GravelSpeedGate * GravelLightCarrier;
            const double GrassL = UnitClamp(Cfg.GrassLightMaxAmp) * SideGrass[Side] * GravelSpeedGate * GravelLightCarrier;
            const double DustL = UnitClamp(Cfg.GravelLightMaxAmp) * SideDust[Side] * GravelLightCarrier;
            SurfaceLight[Side] = UnitClamp(FMath::Max(FMath::Max(GravL, GrassL), DustL));
        }
    }

    // 1e. Physics 1.5 Direction 1: Asymmetric standing-water puddle water-drag impulse,
    // lockup flatspot 1x wheel-rotation thump, and unsprung modal wheel-hop texture.
    // Strictly 0.0 when all four trailing WheelWaterDepthMm/Hydroplane/Flatspot/ModalRms arrays are 0.
    double PuddleHeavy[2] = { 0.0, 0.0 };
    double PuddleLight[2] = { 0.0, 0.0 };
    const double SideWaterMm[2] = {
        FMath::Max(WheelWaterDepthMm[0], WheelWaterDepthMm[2]),
        FMath::Max(WheelWaterDepthMm[1], WheelWaterDepthMm[3])
    };
    if ((SideWaterMm[0] > Defaults::PuddleDepthOnsetMm || SideWaterMm[1] > Defaults::PuddleDepthOnsetMm)
        && SpeedMps > Defaults::PuddleSpeedOnsetMps)
    {
        State.PuddlePhaseRad = WrapPhase(State.PuddlePhaseRad + UE_DOUBLE_TWO_PI * Defaults::PuddleCarrierHz * SafeDt);
        const double PuddleSpeedGate = Smooth01(Defaults::PuddleSpeedOnsetMps, Defaults::PuddleSpeedFullMps, SpeedMps);
        const double PuddleCarrier = Defaults::PuddleCarrierBase
            + Defaults::PuddleCarrierMod * FMath::Sin(State.PuddlePhaseRad);
        for (int32 Side = 0; Side < 2; ++Side)
        {
            if (SideWaterMm[Side] > Defaults::PuddleDepthOnsetMm)
            {
                const double DepthEnv = Smooth01(Defaults::PuddleDepthOnsetMm, Defaults::PuddleDepthFullMm, SideWaterMm[Side]);
                PuddleHeavy[Side] = UnitClamp(Defaults::PuddleHeavyMaxAmp * DepthEnv * PuddleSpeedGate * PuddleCarrier);
                PuddleLight[Side] = UnitClamp(Defaults::PuddleLightMaxAmp * DepthEnv * PuddleSpeedGate * PuddleCarrier);
            }
        }
    }

    double FlatspotHeavy[2] = { 0.0, 0.0 };
    double FlatspotLight[2] = { 0.0, 0.0 };
    const double MaxFlatspot = FMath::Max(FMath::Max(WheelFlatspot[0], WheelFlatspot[1]),
        FMath::Max(WheelFlatspot[2], WheelFlatspot[3]));
    if (MaxFlatspot > Defaults::FlatspotOnset && SpeedMps > Defaults::FlatspotSpeedOnsetMps)
    {
        const double FlatSpeedGate = Smooth01(Defaults::FlatspotSpeedOnsetMps, Defaults::FlatspotSpeedFullMps, SpeedMps);
        double WheelFlatEnv[4] = { 0.0, 0.0, 0.0, 0.0 };
        for (int32 I = 0; I < 4; ++I)
        {
            if (WheelFlatspot[I] <= Defaults::FlatspotOnset) continue;
            const double OmegaRadS = (WheelOmega[I] > 0.1)
                ? WheelOmega[I]
                : (SpeedMps / Defaults::FlatspotFallbackRadiusM);
            State.FlatspotPhaseRad[I] = WrapPhase(State.FlatspotPhaseRad[I] + OmegaRadS * SafeDt);
            const double HalfCos = 0.5 * (1.0 + FMath::Cos(State.FlatspotPhaseRad[I]));
            const double Pulse1x = HalfCos * HalfCos * HalfCos;
            const double Sev = FMath::Clamp(
                (WheelFlatspot[I] - Defaults::FlatspotOnset) / (1.0 - Defaults::FlatspotOnset), 0.0, 1.0);
            const double LoadGate = (LoadN[I] > 0.0)
                ? Smooth01(Defaults::FlatspotLoadOnsetN, Defaults::FlatspotLoadFullN, LoadN[I])
                : 1.0;
            WheelFlatEnv[I] = UnitClamp(Sev * FlatSpeedGate * LoadGate
                * (Defaults::FlatspotPulseBase + Defaults::FlatspotPulseMod * Pulse1x));
        }
        const double LeftFlat = FMath::Max(WheelFlatEnv[0], Defaults::FlatspotRearScale * WheelFlatEnv[2]);
        const double RightFlat = FMath::Max(WheelFlatEnv[1], Defaults::FlatspotRearScale * WheelFlatEnv[3]);
        FlatspotHeavy[0] = UnitClamp(Defaults::FlatspotHeavyMaxAmp
            * (Defaults::FlatspotSameSideWeight * LeftFlat + Defaults::FlatspotCrossSideWeight * RightFlat));
        FlatspotHeavy[1] = UnitClamp(Defaults::FlatspotHeavyMaxAmp
            * (Defaults::FlatspotSameSideWeight * RightFlat + Defaults::FlatspotCrossSideWeight * LeftFlat));
        FlatspotLight[0] = UnitClamp(Defaults::FlatspotLightMaxAmp
            * (Defaults::FlatspotSameSideWeight * LeftFlat + Defaults::FlatspotCrossSideWeight * RightFlat));
        FlatspotLight[1] = UnitClamp(Defaults::FlatspotLightMaxAmp
            * (Defaults::FlatspotSameSideWeight * RightFlat + Defaults::FlatspotCrossSideWeight * LeftFlat));
    }

    double ModalHeavy[2] = { 0.0, 0.0 };
    double ModalLight[2] = { 0.0, 0.0 };
    const double SideModal[2] = {
        FMath::Max(WheelModalRms[0], Defaults::ModalRearScale * WheelModalRms[2]),
        FMath::Max(WheelModalRms[1], Defaults::ModalRearScale * WheelModalRms[3])
    };
    for (int32 Side = 0; Side < 2; ++Side)
    {
        if (SideModal[Side] > Defaults::ModalRmsOnset)
        {
            const double ModalEnv = Smooth01(Defaults::ModalRmsOnset, 1.0, SideModal[Side]);
            ModalHeavy[Side] = UnitClamp(Defaults::ModalHeavyMaxAmp * ModalEnv);
            ModalLight[Side] = UnitClamp(Defaults::ModalLightMaxAmp * ModalEnv);
        }
    }

    // -------------------------------------------------------------------------
    // 2. Light High-Frequency Layer (LeftSmall, RightSmall) & Lockup Shudder
    // -------------------------------------------------------------------------

    // 2a. Front tire slip saturation warning (0.78..1.00..1.50 peak slip).
    const double SlipSpeedGate = Smooth01(Cfg.SlipSpeedOnsetMps, Cfg.SlipSpeedFullMps, SpeedMps);
    const double ScrubHz = FMath::Max(1.0, FiniteOr(Cfg.SlipScrubModHz, Defaults::SlipScrubModHz));
    const double ScrubCarrier = Defaults::SlipScrubCarrierBase
        + Defaults::SlipScrubCarrierMod * FMath::Sin(UE_DOUBLE_TWO_PI * ScrubHz * State.ClockS);
    const double SlipPeakAmp = UnitClamp(Cfg.SlipPeakAmp);
    const double SlipScrubAmp = FMath::Max(SlipPeakAmp, UnitClamp(Cfg.SlipScrubAmp));

    double FrontSlipSig[2] = {0.0, 0.0};
    for (int32 I = 0; I < 2; ++I)
    {
        const double U = SlipAngleRad[I] / PeakSlipRad;
        const double LoadGate = Smooth01(Cfg.SlipLoadOnsetN, Cfg.SlipLoadFullN, LoadN[I]);
        const double Gate = SlipSpeedGate * LoadGate;
        double Curve = 0.0;
        if (U >= Cfg.SlipOnsetRatio)
        {
            if (U < Cfg.SlipPeakRatio)
            {
                Curve = SlipPeakAmp * Smooth01(Cfg.SlipOnsetRatio, Cfg.SlipPeakRatio, U);
            }
            else
            {
                const double ScrubFrac = Smooth01(Cfg.SlipPeakRatio, Cfg.SlipScrubRatio, U);
                Curve = SlipPeakAmp + (SlipScrubAmp - SlipPeakAmp) * ScrubFrac * ScrubCarrier;
            }
        }
        FrontSlipSig[I] = UnitClamp(Curve * Gate);
        // Physics 1.5 Direction 1: HydroplaneFactor > 0.25 attenuates front light-motor grip warning
        // to simulate front tires floating on the water wedge (0 ULP unchanged when <= 0.25).
        if (WheelHydroplane[I] > Defaults::HydroFloatOnset)
        {
            const double FloatFrac = Smooth01(Defaults::HydroFloatOnset, Defaults::HydroFloatFull, WheelHydroplane[I]);
            FrontSlipSig[I] *= FMath::Lerp(1.0, Defaults::HydroFloatMinSlipScale, FloatFrac);
        }
    }

    const double SlipLeftSmall = UnitClamp(
        Defaults::SlipSameSideWeight * FrontSlipSig[0] + Defaults::SlipCrossSideWeight * FrontSlipSig[1]);
    const double SlipRightSmall = UnitClamp(
        Defaults::SlipSameSideWeight * FrontSlipSig[1] + Defaults::SlipCrossSideWeight * FrontSlipSig[0]);

    // 2b. Bosch M5 ABS hydraulic valve pulse (8-16 Hz) & per-side ABS-off lockup scrub.
    double AbsLightSide[2] = {0.0, 0.0};
    double LockHeavySide[2] = {0.0, 0.0};
    const double AbsSpeedGate = Smooth01(Defaults::AbsMinSpeedOnsetMps, Defaults::AbsMinSpeedFullMps, SpeedMps);
    if (AbsSpeedGate > 0.0)
    {
        bool bDumpOrCycle = false;
        bool bAnyLocked = false;
        for (int32 I = 0; I < 4; ++I)
        {
            if (In.WheelAbsValveState[I] == 2 || In.WheelAbsCycles[I] > State.PrevAbsCycles[I])
            {
                bDumpOrCycle = true;
            }
            if (In.bWheelLocked[I])
            {
                bAnyLocked = true;
            }
        }
        const double MaxLockupInt = FMath::Max(FMath::Max(WheelLockup[0], WheelLockup[1]),
            FMath::Max(WheelLockup[2], WheelLockup[3]));

        if (In.bAbsActive)
        {
            const double SoftSq = FMath::Tanh(Defaults::AbsSoftSquareGain * FMath::Sin(State.AbsPhaseRad));
            const double Wave = Defaults::AbsWaveBase + Defaults::AbsWaveMod * SoftSq;
            const double BaseAmp = Defaults::AbsAmpBase + Defaults::AbsAmpDutyScale * MeanAbsDuty;
            const double DumpAdd = bDumpOrCycle ? NonNeg(Cfg.AbsDumpBoost) : 0.0;
            const double AbsPulse = FMath::Min(UnitClamp(Cfg.AbsMaxAmp), (BaseAmp * Wave + DumpAdd) * AbsSpeedGate);
            AbsLightSide[0] = AbsLightSide[1] = AbsPulse;
        }
        else if (MaxLockupInt > 1e-4)
        {
            const double LeftLock = FMath::Max(WheelLockup[0], Defaults::RearLockScrubScale * WheelLockup[2]);
            const double RightLock = FMath::Max(WheelLockup[1], Defaults::RearLockScrubScale * WheelLockup[3]);
            AbsLightSide[0] = UnitClamp(Cfg.LockScrubAmp)
                * (Defaults::LockupSameSideWeight * LeftLock + Defaults::LockupCrossSideWeight * RightLock) * AbsSpeedGate;
            AbsLightSide[1] = UnitClamp(Cfg.LockScrubAmp)
                * (Defaults::LockupSameSideWeight * RightLock + Defaults::LockupCrossSideWeight * LeftLock) * AbsSpeedGate;
            const double LeftHeavyLock = FMath::Max(WheelLockup[0], WheelLockup[2]);
            const double RightHeavyLock = FMath::Max(WheelLockup[1], WheelLockup[3]);
            LockHeavySide[0] = Defaults::LockupHeavyShudderAmp
                * (Defaults::LockupHeavySameSideWeight * LeftHeavyLock + Defaults::LockupHeavyCrossSideWeight * RightHeavyLock) * AbsSpeedGate;
            LockHeavySide[1] = Defaults::LockupHeavyShudderAmp
                * (Defaults::LockupHeavySameSideWeight * RightHeavyLock + Defaults::LockupHeavyCrossSideWeight * LeftHeavyLock) * AbsSpeedGate;
        }
        else if (In.bWheelLocked[0] || In.bWheelLocked[1] || bAnyLocked)
        {
            const bool bFrontLock = In.bWheelLocked[0] || In.bWheelLocked[1];
            const double LockScale = bFrontLock ? 1.0 : Defaults::RearLockScrubScale;
            AbsLightSide[0] = AbsLightSide[1] = UnitClamp(Cfg.LockScrubAmp) * LockScale * AbsSpeedGate;
        }
    }

    // Combine heavy motor channels (Kerb, Surface/Gravel, Puddle, Flatspot, Modal, TC, Burnout, Rear Drift, Lockup Shudder, Floor, Barrier/Collision Hit & Scrape).
    const double SpinDriveHeavyL = FMath::Max(FMath::Max(TcRumble, BurnoutSide[0]), FMath::Max(RearDriftSide[0], LockHeavySide[0]));
    const double SpinDriveHeavyR = FMath::Max(FMath::Max(TcRumble, BurnoutSide[1]), FMath::Max(RearDriftSide[1], LockHeavySide[1]));
    const double ImpactHeavyL = FMath::Max(HitHeavy, CollisionHeavySide[0]);
    const double ImpactHeavyR = FMath::Max(HitHeavy, CollisionHeavySide[1]);
    const double ModalWetHeavyL = FMath::Max(PuddleHeavy[0], FMath::Max(FlatspotHeavy[0], ModalHeavy[0]));
    const double ModalWetHeavyR = FMath::Max(PuddleHeavy[1], FMath::Max(FlatspotHeavy[1], ModalHeavy[1]));
    const double RawLL = UnitClamp(
        FMath::Max(FMath::Max(FMath::Max(KerbSide[0], FMath::Max(SurfaceHeavy[0], ModalWetHeavyL)), SpinDriveHeavyL), FMath::Max(FloorHeavy, ImpactHeavyL))
        + Defaults::HeavyKerbTcOverlapMix * FMath::Min(KerbSide[0], TcRumble));
    const double RawRL = UnitClamp(
        FMath::Max(FMath::Max(FMath::Max(KerbSide[1], FMath::Max(SurfaceHeavy[1], ModalWetHeavyR)), SpinDriveHeavyR), FMath::Max(FloorHeavy, ImpactHeavyR))
        + Defaults::HeavyKerbTcOverlapMix * FMath::Min(KerbSide[1], TcRumble));

    // 2c. High-speed aero micro-buzz (> 40 m/s).
    double AeroBuzz = 0.0;
    if (Contacts > 0 && SpeedMps > Cfg.AeroBuzzStartMps)
    {
        const double Span = FMath::Max(1.0, FiniteOr(Cfg.AeroBuzzSpanMps, Defaults::AeroBuzzSpanMps));
        const double AeroNorm = FMath::Clamp((SpeedMps - Cfg.AeroBuzzStartMps) / Span, 0.0, 1.0);
        AeroBuzz = UnitClamp(Cfg.AeroBuzzMaxAmp) * AeroNorm * AeroNorm;
    }

    const double ModalWetLightL = FMath::Max(PuddleLight[0], FMath::Max(FlatspotLight[0], ModalLight[0]));
    const double ModalWetLightR = FMath::Max(PuddleLight[1], FMath::Max(FlatspotLight[1], ModalLight[1]));
    const double RawLS = UnitClamp(FMath::Max(FMath::Max(FMath::Max(SlipLeftSmall, FMath::Max(SurfaceLight[0], ModalWetLightL)), AbsLightSide[0]), FMath::Max(AeroBuzz, CollisionScrapeLightSide[0])));
    const double RawRS = UnitClamp(FMath::Max(FMath::Max(FMath::Max(SlipRightSmall, FMath::Max(SurfaceLight[1], ModalWetLightR)), AbsLightSide[1]), FMath::Max(AeroBuzz, CollisionScrapeLightSide[1])));

    // -------------------------------------------------------------------------
    // 3. Asymmetric Attack/Release Smoothing & Master Gain
    // -------------------------------------------------------------------------
    State.SmoothLL = SmoothAsymmetric(State.SmoothLL, RawLL, SafeDt, Cfg.AttackTauS, Cfg.ReleaseTauS);
    State.SmoothLS = SmoothAsymmetric(State.SmoothLS, RawLS, SafeDt, Cfg.AttackTauS, Cfg.ReleaseTauS);
    State.SmoothRL = SmoothAsymmetric(State.SmoothRL, RawRL, SafeDt, Cfg.AttackTauS, Cfg.ReleaseTauS);
    State.SmoothRS = SmoothAsymmetric(State.SmoothRS, RawRS, SafeDt, Cfg.AttackTauS, Cfg.ReleaseTauS);

    for (int32 I = 0; I < 4; ++I)
    {
        State.PrevLoadN[I] = LoadN[I];
        State.PrevAbsCycles[I] = In.WheelAbsCycles[I];
    }

    Out.LeftLarge = static_cast<float>(UnitClamp(State.SmoothLL * MasterGain));
    Out.LeftSmall = static_cast<float>(UnitClamp(State.SmoothLS * MasterGain));
    Out.RightLarge = static_cast<float>(UnitClamp(State.SmoothRL * MasterGain));
    Out.RightSmall = static_cast<float>(UnitClamp(State.SmoothRS * MasterGain));
    return Out;
}
} // namespace TourHaptics
