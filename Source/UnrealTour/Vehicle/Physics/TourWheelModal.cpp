#include "TourWheelModal.h"
#include <cmath>

namespace TourWheelModal
{
namespace
{
    FORCEINLINE double FiniteOr(double V, double Fallback = 0.0)
    {
        return FMath::IsFinite(V) ? V : Fallback;
    }

    FORCEINLINE double Smooth01(double Edge0, double Edge1, double X)
    {
        if (!FMath::IsFinite(X)) return 0.0;
        if (Edge1 <= Edge0) return (X >= Edge1) ? 1.0 : 0.0;
        const double T = FMath::Clamp((X - Edge0) / (Edge1 - Edge0), 0.0, 1.0);
        return T * T * (3.0 - 2.0 * T);
    }
}

double EvaluateFlatspotPulse(double PhaseRad)
{
    if (!FMath::IsFinite(PhaseRad))
    {
        return 0.0;
    }
    const double HalfCos = 0.5 * (1.0 + std::cos(PhaseRad));
    const double Bump = HalfCos * HalfCos * HalfCos;
    return (Bump - Constants::FlatspotPulseMean) * Constants::FlatspotPulseInvPeak;
}

double EvaluateFlatspotLoadPerturbationFrac(
    double Flatspot,
    double PhaseRad,
    double WheelSpeedMps)
{
    if (!FMath::IsFinite(Flatspot) || Flatspot <= Constants::FlatspotActiveThreshold)
    {
        return 0.0;
    }
    const double AbsV = FMath::Abs(FiniteOr(WheelSpeedMps, 0.0));
    if (AbsV <= Constants::FlatspotSpeedOnsetMps)
    {
        return 0.0;
    }
    const double Sev = FMath::Clamp(
        (Flatspot - Constants::FlatspotActiveThreshold) / (1.0 - Constants::FlatspotActiveThreshold),
        0.0, 1.0);
    const double SpeedGate = Smooth01(Constants::FlatspotSpeedOnsetMps, Constants::FlatspotSpeedFullMps, AbsV);
    const double Pulse = EvaluateFlatspotPulse(PhaseRad);
    return FMath::Clamp(
        Constants::FlatspotMaxLoadPerturbFrac * Sev * SpeedGate * Pulse,
        -Constants::FlatspotMaxLoadPerturbFrac,
        Constants::FlatspotMaxLoadPerturbFrac);
}

double EvaluateFlatspotFfbNm(
    double FlatspotFL, double FlatspotFR,
    double PhaseFLRad, double PhaseFRRad,
    double SpeedFLMps, double SpeedFRMps,
    double LoadFLN, double LoadFRN)
{
    const bool bActiveL = FMath::IsFinite(FlatspotFL) && FlatspotFL > Constants::FlatspotActiveThreshold;
    const bool bActiveR = FMath::IsFinite(FlatspotFR) && FlatspotFR > Constants::FlatspotActiveThreshold;
    if (!bActiveL && !bActiveR)
    {
        return 0.0;
    }

    double AmpL = 0.0;
    double PulseL = 0.0;
    if (bActiveL)
    {
        const double SevL = FMath::Clamp(
            (FlatspotFL - Constants::FlatspotActiveThreshold) / (1.0 - Constants::FlatspotActiveThreshold),
            0.0, 1.0);
        const double SpeedGateL = Smooth01(Constants::FlatspotSpeedOnsetMps, Constants::FlatspotSpeedFullMps, FMath::Abs(FiniteOr(SpeedFLMps, 0.0)));
        const double LoadGateL = Smooth01(Constants::FlatspotLoadOnsetN, Constants::FlatspotLoadFullN, FMath::Max(0.0, FiniteOr(LoadFLN, 0.0)));
        AmpL = SevL * SpeedGateL * LoadGateL;
        if (AmpL > 0.0)
        {
            PulseL = AmpL * EvaluateFlatspotPulse(PhaseFLRad);
        }
    }

    double AmpR = 0.0;
    double PulseR = 0.0;
    if (bActiveR)
    {
        const double SevR = FMath::Clamp(
            (FlatspotFR - Constants::FlatspotActiveThreshold) / (1.0 - Constants::FlatspotActiveThreshold),
            0.0, 1.0);
        const double SpeedGateR = Smooth01(Constants::FlatspotSpeedOnsetMps, Constants::FlatspotSpeedFullMps, FMath::Abs(FiniteOr(SpeedFRMps, 0.0)));
        const double LoadGateR = Smooth01(Constants::FlatspotLoadOnsetN, Constants::FlatspotLoadFullN, FMath::Max(0.0, FiniteOr(LoadFRN, 0.0)));
        AmpR = SevR * SpeedGateR * LoadGateR;
        if (AmpR > 0.0)
        {
            PulseR = AmpR * EvaluateFlatspotPulse(PhaseFRRad);
        }
    }

    // Right front flatspot kicks rim positive (+), left front negative (-).
    // When both fronts are flatspotted simultaneously (e.g. straight-line dual lockup
    // with matching wheel phases), add a bounded common-mode tie-rod term so the
    // 1x wheel-rotation harmonic does not artificially cancel to zero.
    double Combined = PulseR - PulseL;
    const double MinAmp = FMath::Min(AmpL, AmpR);
    if (MinAmp > 0.0)
    {
        const double MaxAmp = FMath::Max(AmpL, AmpR);
        const double SymRatio = MinAmp / FMath::Max(Constants::MinStepDtS, MaxAmp);
        Combined += Constants::FlatspotSymCoupleGain * SymRatio * 0.5 * (PulseL + PulseR);
    }

    const double TorqueNm = Constants::FlatspotFfbMaxNm * Combined;
    return FMath::Clamp(TorqueNm, -Constants::FlatspotFfbMaxNm, Constants::FlatspotFfbMaxNm);
}

FStepOutput Step(FState& State, const FStepInput& In, double DtS)
{
    FStepOutput Out;

    const double Vz0 = In.bWheelSupported[0] ? FiniteOr(In.UnsprungVzMps[0], 0.0) : 0.0;
    const double Vz1 = In.bWheelSupported[1] ? FiniteOr(In.UnsprungVzMps[1], 0.0) : 0.0;
    const double Vz2 = In.bWheelSupported[2] ? FiniteOr(In.UnsprungVzMps[2], 0.0) : 0.0;
    const double Vz3 = In.bWheelSupported[3] ? FiniteOr(In.UnsprungVzMps[3], 0.0) : 0.0;
    const double Vz[4] = { Vz0, Vz1, Vz2, Vz3 };

    const double Load0 = In.bWheelSupported[0] ? FMath::Max(0.0, FiniteOr(In.WheelLoadN[0], 0.0)) : 0.0;
    const double Load1 = In.bWheelSupported[1] ? FMath::Max(0.0, FiniteOr(In.WheelLoadN[1], 0.0)) : 0.0;
    const double Load2 = In.bWheelSupported[2] ? FMath::Max(0.0, FiniteOr(In.WheelLoadN[2], 0.0)) : 0.0;
    const double Load3 = In.bWheelSupported[3] ? FMath::Max(0.0, FiniteOr(In.WheelLoadN[3], 0.0)) : 0.0;
    const double Load[4] = { Load0, Load1, Load2, Load3 };

    const double FrontVzDiff = Vz1 - Vz0;
    const double FrontLoadDiff = Load1 - Load0;

    const bool bValidDt = FMath::IsFinite(DtS) && DtS > Constants::MinStepDtS;
    if (!State.bInitialized || !bValidDt)
    {
        State.LpFrontVzDiffMps = FrontVzDiff;
        State.LpFrontLoadDiffN = FrontLoadDiff;
        for (int32 I = 0; I < 4; ++I)
        {
            State.LpWheelVzMps[I] = Vz[I];
            State.LpWheelLoadN[I] = Load[I];
            State.WheelModalRms[I] = 0.0;
        }
        State.LastModalFfbNm = 0.0;
        State.LastFlatspotFfbNm = EvaluateFlatspotFfbNm(
            In.Flatspot[0], In.Flatspot[1],
            In.WheelPhaseRad[0], In.WheelPhaseRad[1],
            In.WheelSpeedMps[0], In.WheelSpeedMps[1],
            Load0, Load1);
        State.bInitialized = true;
        Out.ModalFfbNm = 0.0;
        Out.FlatspotFfbNm = State.LastFlatspotFfbNm;
        return Out;
    }

    // Cache exponential filter alphas for constant-dt 960 Hz loops (zero exp() per step).
    if (DtS != State.CachedDtS)
    {
        State.CachedDtS = DtS;
        State.CachedHpAlpha = 1.0 - std::exp(-DtS / Constants::ModalHighPassTauS);
        State.CachedRmsAlpha = 1.0 - std::exp(-DtS / Constants::ModalRmsTauS);
    }
    const double HpAlpha = State.CachedHpAlpha;
    const double RmsAlpha = State.CachedRmsAlpha;

    // 1. Front-axle unsprung wheel-hop & dynamic load high-pass FFB (~5 Hz HPF).
    State.LpFrontVzDiffMps += HpAlpha * (FrontVzDiff - State.LpFrontVzDiffMps);
    State.LpFrontLoadDiffN += HpAlpha * (FrontLoadDiff - State.LpFrontLoadDiffN);
    const double HpFrontVzDiff = FrontVzDiff - State.LpFrontVzDiffMps;
    const double HpFrontLoadDiff = FrontLoadDiff - State.LpFrontLoadDiffN;

    const double AbsVehSpeed = FMath::Abs(FiniteOr(In.VehicleSpeedMps, 0.0));
    const double SpeedGate = Smooth01(Constants::ModalSpeedOnsetMps, Constants::ModalSpeedFullMps, AbsVehSpeed);
    const double RawModalNm = (Constants::ModalVzGainNmPerMps * HpFrontVzDiff
        + Constants::ModalLoadGainNmPerN * HpFrontLoadDiff) * SpeedGate;
    if (FMath::Abs(RawModalNm) <= Constants::ModalZeroDeadbandNm)
    {
        Out.ModalFfbNm = 0.0;
    }
    else
    {
        Out.ModalFfbNm = Constants::ModalFfbMaxNm * std::tanh(RawModalNm / Constants::ModalFfbMaxNm);
    }
    State.LastModalFfbNm = Out.ModalFfbNm;

    // 2. Per-wheel normalized modal RMS [0..1] for gamepad haptics.
    for (int32 I = 0; I < 4; ++I)
    {
        State.LpWheelVzMps[I] += HpAlpha * (Vz[I] - State.LpWheelVzMps[I]);
        State.LpWheelLoadN[I] += HpAlpha * (Load[I] - State.LpWheelLoadN[I]);
        const double HpVz = FMath::Abs(Vz[I] - State.LpWheelVzMps[I]);
        const double HpLoad = FMath::Abs(Load[I] - State.LpWheelLoadN[I]);
        const double Instant = FMath::Clamp(
            FMath::Max(HpVz / Constants::ModalRmsVzRefMps, HpLoad / Constants::ModalRmsLoadRefN) * SpeedGate,
            0.0, 1.0);
        double Rms = State.WheelModalRms[I] + RmsAlpha * (Instant - State.WheelModalRms[I]);
        if (Rms < Constants::ModalRmsZeroFloor)
        {
            Rms = 0.0;
        }
        State.WheelModalRms[I] = Rms;
        Out.WheelModalRms[I] = Rms;
    }

    // 3. Front-axle lockup flatspot 1x wheel-rotation phase harmonic FFB (strictly 0 when <= 0.05).
    Out.FlatspotFfbNm = EvaluateFlatspotFfbNm(
        In.Flatspot[0], In.Flatspot[1],
        In.WheelPhaseRad[0], In.WheelPhaseRad[1],
        In.WheelSpeedMps[0], In.WheelSpeedMps[1],
        Load0, Load1);
    State.LastFlatspotFfbNm = Out.FlatspotFfbNm;

    return Out;
}
} // namespace TourWheelModal
