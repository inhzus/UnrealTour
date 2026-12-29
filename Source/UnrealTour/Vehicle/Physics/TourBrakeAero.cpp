#include "TourBrakeAero.h"
#include "TourAero.h"

namespace TourBrakeAero
{
namespace
{
inline double FiniteOr(double V, double Fallback)
{
    return FMath::IsFinite(V) ? V : Fallback;
}

double Smooth01(double X)
{
    const double C = FMath::Clamp(X, 0., 1.);
    return C * C * (Constants::SmoothStepLinearCoeff - Constants::SmoothStepCubicCoeff * C);
}

const TourAero::FAeroMap& GTMap()
{
    static const TourAero::FAeroMap Map = []()
    {
        TourAero::FAeroMap M = TourAero::FAeroMap::GTRoadCar();
        M.CoolingDragCdA = 0.;
        return M;
    }();
    return Map;
}

TourAero::FAeroState MakeAeroState(const FAeroBrakeInput& In, const FActiveAeroSpec& Spec)
{
    TourAero::FAeroState AS;
    AS.SpeedMps = FMath::Abs(FiniteOr(In.SpeedMps, 0.));
    AS.RideHeightFrontM = FMath::Clamp(
        FiniteOr(In.RideHeightFrontM, Constants::DefaultRideHeightM),
        Constants::MinRideHeightM, Constants::MaxRideHeightM);
    AS.RideHeightRearM = FMath::Clamp(
        FiniteOr(In.RideHeightRearM, Constants::DefaultRideHeightM),
        Constants::MinRideHeightM, Constants::MaxRideHeightM);
    AS.PitchRad = FMath::Clamp(FiniteOr(In.PitchRad, 0.), -Constants::MaxAttitudePitchRollRad, Constants::MaxAttitudePitchRollRad);
    AS.RollRad = FMath::Clamp(FiniteOr(In.RollRad, 0.), -Constants::MaxAttitudePitchRollRad, Constants::MaxAttitudePitchRollRad);
    AS.YawRad = FMath::Clamp(FiniteOr(In.YawRad, 0.), -Constants::MaxAttitudeYawRad, Constants::MaxAttitudeYawRad);
    AS.DraftFactor = FMath::Clamp(FiniteOr(In.DraftFactor, 0.), 0., 1.);
    AS.CoolantTempC = FMath::Clamp(
        FiniteOr(In.CoolantTempC, Constants::DefaultCoolantTempC),
        Constants::MinCoolantTempC, Constants::MaxCoolantTempC);
    (void)Spec;
    return AS;
}
}

FActiveAeroSpec FActiveAeroSpec::Su7ActiveAero()
{
    FActiveAeroSpec S;
    S.AirDensity = Constants::DefaultAirDensityKgM3;
    S.BaseClA = Constants::DefaultBaseClA;
    S.BaseCdA = Constants::DefaultBaseCdA;
    S.BrakeDeltaClA = Constants::DefaultBrakeDeltaClA;
    S.BrakeDeltaCdA = Constants::DefaultBrakeDeltaCdA;
    S.BrakeFrontShare = Constants::DefaultBrakeFrontShare;
    S.PedalThreshold = Constants::DefaultPedalThreshold;
    S.MinSpeedMps = Constants::DefaultMinSpeedMps;
    S.SpeedBlendStartMps = Constants::DefaultSpeedBlendStartMps;
    S.SpeedBlendEndMps = Constants::DefaultSpeedBlendEndMps;
    S.AttackTauS = Constants::DefaultAttackTauS;
    S.ReleaseTauS = Constants::DefaultReleaseTauS;
    S.MaxDeploy = 1.;
    S.WheelbaseM = Constants::DefaultWheelbaseM;
    S.CgFromFrontAxleM = Constants::DefaultCgFromFrontAxleM;
    S.CoolingDeployGain = Constants::DefaultCoolingDeployGain;
    return S;
}

FActiveAeroSpec FActiveAeroSpec::Baseline()
{
    FActiveAeroSpec S;
    S.BrakeDeltaClA = 0.;
    S.BrakeDeltaCdA = 0.;
    S.BrakeFrontShare = Constants::BaselineFrontShare;
    S.CoolingDeployGain = 0.;
    return S;
}

void ResetState(FAeroBrakeState& State)
{
    State = FAeroBrakeState{};
    State.bInitialized = true;
}

double DeployTarget(const FActiveAeroSpec& Spec, double SpeedMps, double BrakePedal)
{
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    const double Pedal = FMath::Clamp(FiniteOr(BrakePedal, 0.), 0., 1.);
    const double Threshold = FMath::Clamp(
        FiniteOr(Spec.PedalThreshold, Constants::DefaultPedalThreshold),
        0., Constants::MaxPedalThreshold);
    if (Pedal <= Threshold || V < FMath::Max(0., Spec.MinSpeedMps)) return 0.;
    const double PedalFactor = Smooth01((Pedal - Threshold) / FMath::Max(Constants::MinPedalActiveSpan, 1. - Threshold));
    const double SpeedStart = FMath::Max(0., FiniteOr(Spec.SpeedBlendStartMps, Constants::DefaultSpeedBlendStartMps));
    const double SpeedEnd = FMath::Max(SpeedStart + Constants::MinSpeedBlendSpanMps,
        FiniteOr(Spec.SpeedBlendEndMps, Constants::DefaultSpeedBlendEndMps));
    const double SpeedFactor = Smooth01((V - SpeedStart) / (SpeedEnd - SpeedStart));
    return FMath::Clamp(PedalFactor * SpeedFactor * FMath::Max(0., Spec.MaxDeploy), 0., 1.);
}

FAeroBrakeOutput StaticEvaluate(const FActiveAeroSpec& Spec, double Deploy,
    const FAeroBrakeInput& In)
{
    FAeroBrakeOutput Out;
    const double V = FMath::Abs(FiniteOr(In.SpeedMps, 0.));
    const double D = FMath::Clamp(FiniteOr(Deploy, 0.), 0., 1.);
    const TourAero::FAeroState AS = MakeAeroState(In, Spec);
    const TourAero::FAeroOutput Base = TourAero::Evaluate(AS, GTMap());
    Out.BaseDragN = Base.DragN;
    Out.BaseDownforceN = Base.DownforceN;
    Out.bStalledFront = Base.bStalledFront;
    Out.bStalledRear = Base.bStalledRear;

    const double Rho = FMath::Max(Constants::MinAirDensityKgM3, FiniteOr(Spec.AirDensity, Constants::DefaultAirDensityKgM3));
    const double Q = .5 * Rho * V * V;
    const double ExtraDown = Q * FMath::Max(0., Spec.BrakeDeltaClA) * D;
    const double ExtraDrag = Q * FMath::Max(0., Spec.BrakeDeltaCdA) * D;
    const double Share = FMath::Clamp(
        FiniteOr(Spec.BrakeFrontShare, Constants::DefaultBrakeFrontShare),
        Constants::MinBrakeFrontShare, Constants::MaxBrakeFrontShare);

    Out.FrontDownN = Base.FrontDownN + ExtraDown * Share;
    Out.RearDownN = Base.RearDownN + ExtraDown * (1. - Share);
    Out.DownforceN = Out.FrontDownN + Out.RearDownN;
    Out.ExtraDownN = ExtraDown;
    Out.ExtraDragN = ExtraDrag;
    Out.DragN = Base.DragN + ExtraDrag;
    Out.Deploy = D;
    Out.FrontBalance = Out.DownforceN > Constants::DownforceDenomEpsN
        ? Out.FrontDownN / Out.DownforceN
        : Constants::BaselineFrontShare;

    // Apply the base roll-driven left/right downforce split to the active part.
    const double BaseRight = Base.DownforceN > Constants::DownforceDenomEpsN
        ? FMath::Clamp(Base.RightDownN / Base.DownforceN, Constants::MinSideShare, Constants::MaxSideShare)
        : .5;
    const double LeftShare = 1. - BaseRight;
    Out.WheelDownN[0] = Out.FrontDownN * LeftShare;
    Out.WheelDownN[1] = Out.FrontDownN * BaseRight;
    Out.WheelDownN[2] = Out.RearDownN * LeftShare;
    Out.WheelDownN[3] = Out.RearDownN * BaseRight;

    const double Wb = FMath::Max(Constants::MinWheelbaseM, FiniteOr(Spec.WheelbaseM, Constants::DefaultWheelbaseM));
    const double Cg = FiniteOr(Spec.CgFromFrontAxleM, Constants::DefaultCgFromFrontAxleM);
    Out.CopFromFrontM = Out.DownforceN > Constants::DownforceDenomEpsN
        ? Wb * (1. - Out.FrontBalance)
        : Constants::DefaultCopFromFrontM;
    Out.PitchMomentNm = Out.DownforceN * (Out.CopFromFrontM - Cg);
    Out.SideForceN = Base.SideForceN;
    Out.YawMomentNm = Base.YawMomentNm;
    Out.CdAEffective = Q > Constants::DynamicPressureEpsPa ? Out.DragN / Q : Spec.BaseCdA;
    Out.ClAEffective = Q > Constants::DynamicPressureEpsPa ? Out.DownforceN / Q : Spec.BaseClA;
    Out.CoolingAirflow = FMath::Clamp(1. + FMath::Max(0., Spec.CoolingDeployGain) * D, 1., Constants::MaxCoolingAirflowScale);
    return Out;
}

FAeroBrakeOutput Step(FAeroBrakeState& State, const FActiveAeroSpec& Spec,
    const FAeroBrakeInput& In)
{
    if (!State.bInitialized) ResetState(State);
    const double Dt = FMath::IsFinite(In.Dt) && In.Dt > 0. ? In.Dt : 0.;
    const double Target = DeployTarget(Spec, In.SpeedMps, In.BrakePedal);
    State.Target = Target;
    if (Dt > 0.)
    {
        const bool bRising = Target >= State.Deploy;
        const double Tau = bRising ? FMath::Max(0., Spec.AttackTauS) : FMath::Max(0., Spec.ReleaseTauS);
        if (Tau > Constants::MinActuatorTauS)
        {
            const double Alpha = 1. - FMath::Exp(-Dt / Tau);
            State.Deploy += (Target - State.Deploy) * Alpha;
        }
        else State.Deploy = Target;
        State.Deploy = FMath::Clamp(State.Deploy, 0., 1.);
    }
    FAeroBrakeOutput Out = StaticEvaluate(Spec, State.Deploy, In);
    Out.Deploy = State.Deploy;
    return Out;
}

double DragAtSpeed(double SpeedMps, const FActiveAeroSpec& Spec)
{
    FAeroBrakeInput In;
    In.SpeedMps = SpeedMps;
    In.RideHeightFrontM = Constants::DefaultRideHeightM;
    In.RideHeightRearM = Constants::DefaultRideHeightM;
    In.CoolantTempC = Constants::LevelCoolantTempC;
    return StaticEvaluate(Spec, 0., In).DragN;
}

double DownforceAtSpeed(double SpeedMps, const FActiveAeroSpec& Spec)
{
    FAeroBrakeInput In;
    In.SpeedMps = SpeedMps;
    In.RideHeightFrontM = Constants::DefaultRideHeightM;
    In.RideHeightRearM = Constants::DefaultRideHeightM;
    In.CoolantTempC = Constants::LevelCoolantTempC;
    return StaticEvaluate(Spec, 0., In).DownforceN;
}

double CoolingAirflow(double SpeedMps, double Deploy, double DuctOpening)
{
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    const double D = FMath::Clamp(FiniteOr(Deploy, 0.), 0., 1.);
    const double Open = FMath::Clamp(FiniteOr(DuctOpening, 1.), 0., 1.);
    return FMath::Clamp(
        Constants::CoolingBaseAirflow
            + Constants::CoolingDuctGain * Open
            + Constants::CoolingDeployAirflowGain * D
            + Constants::CoolingSpeedAirflowGain * FMath::Sqrt(V / Constants::CoolingRefSpeedMps) * Open,
        Constants::CoolingMinAirflow, Constants::CoolingMaxAirflow);
}
}
