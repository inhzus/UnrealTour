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
    return C * C * (3. - 2. * C);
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
    AS.RideHeightFrontM = FMath::Clamp(FiniteOr(In.RideHeightFrontM, .10), .015, .45);
    AS.RideHeightRearM = FMath::Clamp(FiniteOr(In.RideHeightRearM, .10), .015, .45);
    AS.PitchRad = FMath::Clamp(FiniteOr(In.PitchRad, 0.), -.35, .35);
    AS.RollRad = FMath::Clamp(FiniteOr(In.RollRad, 0.), -.35, .35);
    AS.YawRad = FMath::Clamp(FiniteOr(In.YawRad, 0.), -1.2, 1.2);
    AS.DraftFactor = FMath::Clamp(FiniteOr(In.DraftFactor, 0.), 0., 1.);
    AS.CoolantTempC = FMath::Clamp(FiniteOr(In.CoolantTempC, 60.), -40., 150.);
    (void)Spec;
    return AS;
}
}

FActiveAeroSpec FActiveAeroSpec::GT3Race()
{
    FActiveAeroSpec S;
    S.AirDensity = 1.225;
    S.BaseClA = .48;
    S.BaseCdA = .72;
    S.BrakeDeltaClA = .95;
    S.BrakeDeltaCdA = .10;
    S.BrakeFrontShare = .44;
    S.PedalThreshold = .06;
    S.MinSpeedMps = 6.;
    S.SpeedBlendStartMps = 8.;
    S.SpeedBlendEndMps = 28.;
    S.AttackTauS = .12;
    S.ReleaseTauS = .18;
    S.MaxDeploy = 1.;
    S.WheelbaseM = 3.0;
    S.CgFromFrontAxleM = 1.55;
    S.CoolingDeployGain = .25;
    return S;
}

FActiveAeroSpec FActiveAeroSpec::Baseline()
{
    FActiveAeroSpec S;
    S.BrakeDeltaClA = 0.;
    S.BrakeDeltaCdA = 0.;
    S.BrakeFrontShare = .40;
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
    const double Threshold = FMath::Clamp(FiniteOr(Spec.PedalThreshold, .06), 0., .5);
    if (Pedal <= Threshold || V < FMath::Max(0., Spec.MinSpeedMps)) return 0.;
    const double PedalFactor = Smooth01((Pedal - Threshold) / FMath::Max(.05, 1. - Threshold));
    const double SpeedStart = FMath::Max(0., FiniteOr(Spec.SpeedBlendStartMps, 8.));
    const double SpeedEnd = FMath::Max(SpeedStart + .5, FiniteOr(Spec.SpeedBlendEndMps, 28.));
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

    const double Rho = FMath::Max(.2, FiniteOr(Spec.AirDensity, 1.225));
    const double Q = .5 * Rho * V * V;
    const double ExtraDown = Q * FMath::Max(0., Spec.BrakeDeltaClA) * D;
    const double ExtraDrag = Q * FMath::Max(0., Spec.BrakeDeltaCdA) * D;
    const double Share = FMath::Clamp(FiniteOr(Spec.BrakeFrontShare, .44), .2, .8);

    Out.FrontDownN = Base.FrontDownN + ExtraDown * Share;
    Out.RearDownN = Base.RearDownN + ExtraDown * (1. - Share);
    Out.DownforceN = Out.FrontDownN + Out.RearDownN;
    Out.ExtraDownN = ExtraDown;
    Out.ExtraDragN = ExtraDrag;
    Out.DragN = Base.DragN + ExtraDrag;
    Out.Deploy = D;
    Out.FrontBalance = Out.DownforceN > 1.e-6 ? Out.FrontDownN / Out.DownforceN : .40;

    // Apply the base roll-driven left/right downforce split to the active part.
    const double BaseRight = Base.DownforceN > 1.e-6
        ? FMath::Clamp(Base.RightDownN / Base.DownforceN, .05, .95) : .5;
    const double LeftShare = 1. - BaseRight;
    Out.WheelDownN[0] = Out.FrontDownN * LeftShare;
    Out.WheelDownN[1] = Out.FrontDownN * BaseRight;
    Out.WheelDownN[2] = Out.RearDownN * LeftShare;
    Out.WheelDownN[3] = Out.RearDownN * BaseRight;

    const double Wb = FMath::Max(1., FiniteOr(Spec.WheelbaseM, 3.));
    const double Cg = FiniteOr(Spec.CgFromFrontAxleM, 1.55);
    Out.CopFromFrontM = Out.DownforceN > 1.e-6 ? Wb * (1. - Out.FrontBalance) : 1.8;
    Out.PitchMomentNm = Out.DownforceN * (Out.CopFromFrontM - Cg);
    Out.SideForceN = Base.SideForceN;
    Out.YawMomentNm = Base.YawMomentNm;
    Out.CdAEffective = Q > 1.e-9 ? Out.DragN / Q : Spec.BaseCdA;
    Out.ClAEffective = Q > 1.e-9 ? Out.DownforceN / Q : Spec.BaseClA;
    Out.CoolingAirflow = FMath::Clamp(1. + FMath::Max(0., Spec.CoolingDeployGain) * D, 1., 1.5);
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
        if (Tau > 1.e-6)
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
    In.RideHeightFrontM = .10;
    In.RideHeightRearM = .10;
    In.CoolantTempC = 25.;
    return StaticEvaluate(Spec, 0., In).DragN;
}

double DownforceAtSpeed(double SpeedMps, const FActiveAeroSpec& Spec)
{
    FAeroBrakeInput In;
    In.SpeedMps = SpeedMps;
    In.RideHeightFrontM = .10;
    In.RideHeightRearM = .10;
    In.CoolantTempC = 25.;
    return StaticEvaluate(Spec, 0., In).DownforceN;
}

double CoolingAirflow(double SpeedMps, double Deploy, double DuctOpening)
{
    const double V = FMath::Max(0., FiniteOr(SpeedMps, 0.));
    const double D = FMath::Clamp(FiniteOr(Deploy, 0.), 0., 1.);
    const double Open = FMath::Clamp(FiniteOr(DuctOpening, 1.), 0., 1.);
    return FMath::Clamp(.6 + .3 * Open + .25 * D + .25 * FMath::Sqrt(V / 40.) * Open, .5, 1.6);
}
}
