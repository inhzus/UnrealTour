#include "TourTire.h"

namespace TourTire
{
namespace
{
inline double SignOf(double Value)
{
    return Value > 0.0 ? 1.0 : (Value < 0.0 ? -1.0 : 0.0);
}

inline double FiniteOr(double Value, double Fallback)
{
    return FMath::IsFinite(Value) ? Value : Fallback;
}

inline double Hypot(double X, double Y)
{
    return FMath::Sqrt(X * X + Y * Y);
}

int32 SurfaceIndex(ESurface Surface)
{
    return FMath::Clamp(static_cast<int32>(Surface), 0, SurfaceCount - 1);
}

double CamberGripFactor(double CamberRad, const FParams& P)
{
    const double Ref = FMath::Max(P.CamberRefRad, Constants::MinCamberRefRad);
    const double Ratio = FMath::Min(FMath::Abs(CamberRad) / Ref, Constants::CamberRatioMax);
    const double Loss = FMath::Max(0.0, P.CamberGripLoss) * Ratio * Ratio;
    return FMath::Clamp(1.0 - Loss, Constants::CamberGripMinScale, 1.0);
}

FOutputs EvaluateInternal(const FInputs& In, const FParams& P, ECombinedMode Mode,
    double ThermalScale, double WearScale, double PressureScale)
{
    FOutputs O;
    O.ThermalScale = ThermalScale;
    O.WearScale = WearScale;
    O.PressureScale = PressureScale;

    // Any non-finite or non-positive load input produces a safe zero force.
    if (!FMath::IsFinite(In.LoadN) || !FMath::IsFinite(In.ForwardSpeed) ||
        !FMath::IsFinite(In.SlipRatio) || !FMath::IsFinite(In.SlipAngle) ||
        !FMath::IsFinite(In.CamberRad) || !FMath::IsFinite(In.ToeRad) ||
        !FMath::IsFinite(In.SteerRad) || !FMath::IsFinite(In.Wetness) ||
        !FMath::IsFinite(In.GripScale) || In.LoadN <= 0.0)
    {
        O.CombinedRho = 0.0;
        return O;
    }

    const double Load = In.LoadN;
    const double Speed = In.ForwardSpeed;
    const double PeakRatio = FMath::Max(P.PeakSlipRatio, Constants::MinSlipShapeParam);
    const double PeakAngle = FMath::Max(P.PeakSlipAngle, Constants::MinSlipShapeParam);

    const double MaxKappa = FMath::Max(P.MaxSlipRatio, Constants::MinSlipClampParam);
    const double MaxAlpha = FMath::Max(P.MaxSlipAngleRad, Constants::MinSlipClampParam);
    const double Kappa = FMath::Clamp(In.SlipRatio, -MaxKappa, MaxKappa);
    const double Alpha = FMath::Clamp(In.SlipAngle - In.SteerRad - In.ToeRad, -MaxAlpha, MaxAlpha);
    const double Camber = FMath::Clamp(In.CamberRad, -Constants::CamberEvalClampRad, Constants::CamberEvalClampRad);

    const double MuSurface = SurfaceMu(In.Surface, In.Wetness, P);
    const double LoadSens = LoadSensitivity(Load, P);
    const double CamberGrip = CamberGripFactor(Camber, P);
    const double Thermal = FMath::Clamp(FiniteOr(ThermalScale, 1.0), 0.0, Constants::MaxStateGripMultiplier);
    const double Wear = FMath::Clamp(FiniteOr(WearScale, 1.0), 0.0, Constants::MaxStateGripMultiplier);
    const double Pressure = FMath::Clamp(FiniteOr(PressureScale, 1.0), 0.0, Constants::MaxStateGripMultiplier);
    const double GripScale = FMath::Clamp(In.GripScale, 0.0, 1.0) * Thermal * Wear * Pressure;

    const double Mu = MuSurface * LoadSens * CamberGrip * GripScale;
    const double GripN = Load * Mu;

    O.SurfaceMu = MuSurface;
    O.LoadSensitivity = LoadSens;
    O.CamberGripScale = CamberGrip;
    O.GripScaleApplied = GripScale;
    O.GripN = GripN;
    O.Mu = Mu;
    O.SlipRatioEff = Kappa;
    O.SlipAngleEff = Alpha;
    O.NormalizedLongSlip = Kappa / PeakRatio;
    O.NormalizedLatSlip = -Alpha / PeakAngle;
    O.SlipRatioRelaxed = Kappa;
    O.SlipAngleRelaxed = Alpha;
    O.RollingResistanceN = -FMath::Clamp(Speed / Constants::RollingSignRampMps, -1.0, 1.0)
        * SurfaceRollingResistance(In.Surface, In.Wetness, P) * Load;

    if (!(GripN > 0.0)) return O;

    double Fx = 0.0, Fy = 0.0;
    double Rho = Hypot(Kappa / PeakRatio, -Alpha / PeakAngle);
    if (Mode == ECombinedMode::FrictionEllipse)
    {
        // Normalized slip vector: sx along the slip ratio, sy opposing the
        // slip angle. Force magnitude follows SlipShape(rho) and points along
        // the slip vector, giving natural combined-slip trade-off.
        const double TanAlpha = FMath::Tan(Alpha);
        const double TanPeak = FMath::Max(FMath::Tan(PeakAngle), Constants::MinSlipShapeParam);
        const double Sx = Kappa / PeakRatio;
        const double Sy = -TanAlpha / TanPeak;
        Rho = Hypot(Sx, Sy);
        const double Shape = SlipShape(Rho, P);
        if (Rho > Constants::FrictionCircleEps)
        {
            const double Magnitude = GripN * Shape;
            Fx = Magnitude * Sx / Rho;
            Fy = Magnitude * Sy / Rho;
        }
    }
    else
    {
        // Production compatibility: lateral force follows the slip-angle curve
        // untouched by drive/brake demand; longitudinal force uses the
        // remaining friction ellipse.
        const double Qy = -Alpha / PeakAngle;
        const double SLat = SlipShape(FMath::Abs(Qy), P);
        Fy = GripN * SLat * SignOf(Qy);
        const double Sx = SlipShape(FMath::Abs(Kappa) / PeakRatio, P);
        const double Demand = GripN * Sx;
        const double Cap = GripN * LongitudinalLimit(Qy, P);
        Fx = SignOf(Kappa) * FMath::Min(Demand, Cap);
    }

    O.NormalizedLongSlip = Kappa / PeakRatio;
    O.NormalizedLatSlip = -Alpha / PeakAngle;
    O.CombinedRho = Rho;

    // Camber thrust points toward the direction the tire leans. Compatibility
    // with camber == 0 is untouched.
    const double CamberThrust = GripN * P.CamberStiffness * FMath::Sin(Camber);
    Fy += CamberThrust;

    // Hard friction-circle guard (also keeps camber thrust inside the limit).
    double Mag = Hypot(Fx, Fy);
    if (Mag > GripN * (1.0 + Constants::FrictionCircleEps))
    {
        const double Scale = GripN / Mag;
        Fx *= Scale;
        Fy *= Scale;
        Mag = GripN;
    }

    O.Fx = FMath::IsFinite(Fx) ? Fx : 0.0;
    O.Fy = FMath::IsFinite(Fy) ? Fy : 0.0;
    O.CamberThrustN = FMath::IsFinite(CamberThrust) ? CamberThrust : 0.0;
    O.Utilization = GripN > 0.0 ? Mag / GripN : 0.0;
    O.bSliding = Rho > 1.0;
    O.LongitudinalStiffnessNPerKappa = GripN * Constants::CubicLinearSlopeCoeff / PeakRatio;

    // Pneumatic trail shrinks as the contact patch saturates; the resulting
    // aligning torque opposes the slip angle (positive alpha -> Fy negative ->
    // torque negative).
    const double Trail = P.PneumaticTrailM / (1.0 + Constants::PneumaticTrailRhoGain * Rho * Rho);
    O.PneumaticTrailM = FMath::IsFinite(Trail) ? Trail : 0.0;
    O.AlignTorqueNm = FMath::IsFinite(O.PneumaticTrailM * O.Fy) ? O.PneumaticTrailM * O.Fy : 0.0;

    // Slip power is the frictional dissipation that heats the tire. The low
    // speed floor gives a finite slip velocity at standstill wheelspin.
    const double Veff = FMath::Max(FMath::Abs(Speed), FMath::Max(P.SlipSpeedFloorMps, Constants::MinSpeedDenomFloorMps));
    const double VLong = Kappa * Veff;
    const double VLat = FMath::Tan(FMath::Clamp(Alpha, -Constants::SlipPowerTanClampRad, Constants::SlipPowerTanClampRad)) * Veff;
    const double Power = FMath::Abs(O.Fx * VLong) + FMath::Abs(O.Fy * VLat);
    O.SlipPowerW = FMath::IsFinite(Power) ? FMath::Max(0.0, Power) : 0.0;
    return O;
}

void UpdateRelaxation(FTireState& State, const FInputs& In, const FParams& P, double Dt)
{
    if (!FMath::IsFinite(Dt) || !(Dt > 0.0)) return;
    const int32 Surf = SurfaceIndex(In.Surface);
    const double RelaxScale = P.SurfaceRelaxScale[Surf] > 0.0 ? P.SurfaceRelaxScale[Surf] : 1.0;
    const double Speed = FMath::Max(FMath::Abs(FiniteOr(In.ForwardSpeed, 0.0)), FMath::Max(P.LowSpeedFloorMps, Constants::MinSpeedDenomFloorMps));
    const double TauK = FMath::Max(Constants::MinRelaxTauS, FMath::Max(P.RelaxLongM, 0.0) * RelaxScale / Speed);
    const double TauA = FMath::Max(Constants::MinRelaxTauS, FMath::Max(P.RelaxLatM, 0.0) * RelaxScale / Speed);
    const double MaxK = FMath::Max(P.MaxSlipRatio, Constants::MinSlipClampParam);
    const double MaxA = FMath::Max(P.MaxSlipAngleRad, Constants::MinSlipClampParam);
    const double TargetK = FMath::Clamp(FiniteOr(In.SlipRatio, 0.0), -MaxK, MaxK);
    const double TargetA = FMath::Clamp(FiniteOr(In.SlipAngle, 0.0), -MaxA, MaxA);

    if (!State.bInitialized)
    {
        State.RelaxKappa = TargetK;
        State.RelaxAlpha = TargetA;
        State.bInitialized = true;
        State.bWasHot = State.TreadC >= P.WindowLowC;
        if (!(State.ColdPressureKPa > 0.0)) State.ColdPressureKPa = P.ColdPressureKPa;
        if (!(State.PressureKPa > 0.0))
        {
            State.PressureKPa = State.ColdPressureKPa * (State.TreadC + KelvinOffsetC)
                / FMath::Max(1.0, P.AmbientC + KelvinOffsetC);
        }
        return;
    }
    const double AlphaK = 1.0 - FMath::Exp(-Dt / TauK);
    const double AlphaA = 1.0 - FMath::Exp(-Dt / TauA);
    State.RelaxKappa += (TargetK - State.RelaxKappa) * AlphaK;
    State.RelaxAlpha += (TargetA - State.RelaxAlpha) * AlphaA;
    State.RelaxKappa = FMath::Clamp(FiniteOr(State.RelaxKappa, TargetK), -MaxK, MaxK);
    State.RelaxAlpha = FMath::Clamp(FiniteOr(State.RelaxAlpha, TargetA), -MaxA, MaxA);
}

void UpdateThermalWear(FTireState& State, const FInputs& In, const FOutputs& Out,
    const FParams& P, double Dt)
{
    if (!FMath::IsFinite(Dt) || !(Dt > 0.0)) return;

    const double Speed = FMath::Abs(FiniteOr(In.ForwardSpeed, 0.0));
    const double Load = FMath::Max(0.0, FiniteOr(In.LoadN, 0.0));
    const double Power = (Load > 0.0 && Out.GripN > 0.0) ? FMath::Max(0.0, FiniteOr(Out.SlipPowerW, 0.0)) : 0.0;
    const double Wetness = FMath::Clamp(FiniteOr(In.Wetness, 0.0), 0.0, 1.0);
    const double RollingPowerW = (Load > 0.0)
        ? ((FMath::IsFinite(In.RollingPowerW) && In.RollingPowerW >= 0.0)
            ? In.RollingPowerW
            : (SurfaceRollingResistance(In.Surface, Wetness, P) * Load * Speed))
        : 0.0;

    double Tt = FMath::Clamp(FiniteOr(State.TreadC, P.OptimalTempC), P.MinTreadC, P.MaxTreadC);
    double Tc = FMath::Clamp(FiniteOr(State.CarcassC, P.OptimalTempC), P.MinTreadC, P.MaxTreadC);
    double Tg = FMath::Clamp(FiniteOr(State.GasRimC, Tc), P.MinTreadC, P.MaxTreadC);
    const double Ct = FMath::Max(P.TreadHeatCapacityJPerK, Constants::MinHeatCapacityJPerK);
    const double Cc = FMath::Max(P.CarcassHeatCapacityJPerK, Constants::MinHeatCapacityJPerK);
    const double Cg = FMath::Max(P.GasRimHeatCapacityJPerK, Constants::MinHeatCapacityJPerK);
    const double KcoolT = FMath::Max(0.0, P.CoolBaseWPerK + P.CoolSpeedWPerKPerMps * Speed);
    const double KcoolC = FMath::Max(0.0, P.CarcassCoolWPerK + P.CarcassCoolSpeedWPerKPerMps * Speed);
    const double Ktc = FMath::Max(0.0, P.TreadCarcassWPerK);
    const double Kroad = FMath::Max(0.0, P.RoadConductionWPerK);
    const double Kwet = (Wetness > TourSurfaceTable::Constants::SmallPositiveEps)
        ? (Wetness * FMath::Max(0.0, P.WetEvapCoolBaseWPerK + P.WetEvapCoolSpeedWPerKPerMps * Speed))
        : 0.0;
    const double Q_Tread = Power * FMath::Max(0.0, P.HeatFraction)
        + RollingPowerW * FMath::Max(0.0, P.RollingHysteresisTreadFraction);
    const double Q_Carcass = Power * FMath::Max(0.0, P.CarcassHeatFraction)
        + RollingPowerW * FMath::Max(0.0, P.RollingHysteresisCarcassFraction);
    const double Ambient = P.AmbientC;
    const double DryRoadC = (FMath::IsFinite(In.RoadTempC) && In.RoadTempC > Constants::SentinelUnsetTempC)
        ? FMath::Clamp(In.RoadTempC, P.MinTreadC, P.MaxTreadC)
        : Ambient;
    const double RoadC = (Wetness > TourSurfaceTable::Constants::SmallPositiveEps)
        ? FMath::Lerp(DryRoadC, DefaultWetRoadTempC, Wetness)
        : DryRoadC;
    const bool bRimCoupled = (P.BrakeToRimWPerK > TourSurfaceTable::Constants::SmallPositiveEps)
        && FMath::IsFinite(In.BrakeRotorTempC) && (In.BrakeRotorTempC > Constants::SentinelUnsetTempC);
    const double RotorC = bRimCoupled
        ? FMath::Clamp(In.BrakeRotorTempC, P.MinTreadC, MaxBrakeRotorTempC)
        : Tc;
    const double KbrakeRim = bRimCoupled ? FMath::Max(0.0, P.BrakeToRimWPerK) : 0.0;
    const double KrimCarc = bRimCoupled ? FMath::Max(0.0, P.RimToCarcassWPerK) : 0.0;
    const double KcoolRim = bRimCoupled
        ? FMath::Max(0.0, P.RimCoolBaseWPerK + P.RimCoolSpeedWPerKPerMps * Speed)
        : 0.0;

    const int32 SubSteps = FMath::Clamp(
        FMath::CeilToInt32(Dt / Constants::ThermalSubstepMaxDtS), 1, Constants::ThermalMaxSubsteps);
    const double H = Dt / double(SubSteps);
    for (int32 K = 0; K < SubSteps; ++K)
    {
        const double Exchange = Ktc * (Tt - Tc);
        const double RoadCool = (Kroad + Kwet) * (Tt - RoadC);
        const double RimToCarc = bRimCoupled ? (KrimCarc * (Tg - Tc)) : 0.0;
        const double NextT = Tt + H * (Q_Tread - Exchange - KcoolT * (Tt - Ambient) - RoadCool) / Ct;
        const double NextC = Tc + H * (Q_Carcass + Exchange + RimToCarc - KcoolC * (Tc - Ambient)) / Cc;
        if (bRimCoupled)
        {
            const double BrakeToRim = KbrakeRim * (RotorC - Tg);
            const double CoolRim = KcoolRim * (Tg - Ambient);
            const double NextG = Tg + H * (BrakeToRim - RimToCarc - CoolRim) / Cg;
            Tg = FMath::Clamp(FiniteOr(NextG, Ambient), P.MinTreadC, P.MaxTreadC);
        }
        else
        {
            Tg = FMath::Clamp(FiniteOr(NextC, Ambient), P.MinTreadC, P.MaxTreadC);
        }
        Tt = FMath::Clamp(FiniteOr(NextT, Ambient), P.MinTreadC, P.MaxTreadC);
        Tc = FMath::Clamp(FiniteOr(NextC, Ambient), P.MinTreadC, P.MaxTreadC);
    }
    State.TreadC = Tt;
    State.CarcassC = Tc;
    State.GasRimC = Tg;

    // Delegate wear/graining/heat-cycle condition tracking to unified StepConditionOnly (0 ULP identical).
    StepConditionOnly(State, Power, Tt, P, Dt, 1.0);

    // [Source/Rationale] Ideal-gas hot tire pressure tracks bulk cavity gas
    // temperature: rim/gas (55%) + carcass (45%) when brake-rotor rim coupling
    // is active, or carcass (70%) + tread (30%) in legacy 2-node mode.
    const double GasTempC = bRimCoupled
        ? (CavityGasRimWeight * State.GasRimC + (1.0 - CavityGasRimWeight) * State.CarcassC)
        : (CavityGasCarcassWeight * State.CarcassC + (1.0 - CavityGasCarcassWeight) * State.TreadC);
    const double ColdP = State.ColdPressureKPa > 0.0 ? State.ColdPressureKPa : P.ColdPressureKPa;
    const double HotP = ColdP * (GasTempC + KelvinOffsetC) / FMath::Max(1.0, P.AmbientC + KelvinOffsetC);
    State.PressureKPa = FMath::Clamp(FiniteOr(HotP, ColdP),
        ColdP * Constants::MinHotPressureRatio, ColdP * Constants::MaxHotPressureRatio);
    State.LastThermalScale = ThermalGripScale(State.TreadC, P);
}
}

FParams ProductionCompatParams()
{
    return FParams{};
}

double SurfaceMu(ESurface Surface, double Wetness, const FParams& P)
{
    return TourSurfaceTable::EvaluateSurfaceMu(
        static_cast<TourSurfaceTable::ETourSurfaceId>(SurfaceIndex(Surface)),
        Wetness,
        P.SurfaceMu);
}

double SurfaceRollingResistance(ESurface Surface, double Wetness, const FParams& P)
{
    return TourSurfaceTable::EvaluateRollingResistance(
        static_cast<TourSurfaceTable::ETourSurfaceId>(SurfaceIndex(Surface)),
        Wetness,
        P.SurfaceRolling);
}

double LoadSensitivity(double LoadN, const FParams& P)
{
    if (!(LoadN > 0.0) || !FMath::IsFinite(LoadN)) return 0.0;
    return FMath::Clamp(1.0 - P.LoadSlope * (LoadN / FMath::Max(P.LoadRefN, 1.0) - 1.0),
        P.LoadClampMin, P.LoadClampMax);
}

double GripAtLoadMu(double LoadN, double MuSurface, const FParams& P)
{
    if (!(LoadN > 0.0) || !FMath::IsFinite(LoadN) || !FMath::IsFinite(MuSurface)) return 0.0;
    return FMath::Max(0.0, LoadN) * FMath::Max(0.0, MuSurface) * LoadSensitivity(LoadN, P);
}

double GripAtLoad(double LoadN, ESurface Surface, double Wetness, const FParams& P)
{
    return GripAtLoadMu(LoadN, SurfaceMu(Surface, Wetness, P), P);
}

double SlipShape(double R, const FParams& P)
{
    if (!(R > 0.0)) return 0.0;
    if (R <= 1.0)
    {
        const double T = 1.0 - R;
        return 1.0 - T * T * T;
    }
    const double Width = FMath::Max(P.SlideWidth, Constants::MinSlipShapeParam);
    const double Z = (R - 1.0) / Width;
    return P.SlideGrip + (1.0 - P.SlideGrip) / (1.0 + Z * Z);
}

double LongitudinalLimit(double Qy, const FParams& P)
{
    const double S = SlipShape(FMath::Abs(Qy), P);
    return FMath::Sqrt(FMath::Max(0.0, 1.0 - S * S));
}

double ThermalGripScale(double TempC, const FParams& P)
{
    if (!FMath::IsFinite(TempC)) return 1.0;
    const double Low = FMath::Max(P.WindowLowC, P.ColdTempC + 1.0);
    const double High = FMath::Max(P.WindowHighC, Low);
    if (TempC >= Low && TempC <= High) return 1.0;
    if (TempC < Low)
    {
        const double Span = FMath::Max(Low - P.ColdTempC, 1.0);
        const double T = FMath::Clamp((TempC - P.ColdTempC) / Span, 0.0, 1.0);
        return FMath::Clamp(FMath::Lerp(P.ColdGrip, 1.0, T), P.ColdGrip, 1.0);
    }
    const double Span = FMath::Max(P.HotTempC - High, 1.0);
    const double T = FMath::Clamp((TempC - High) / Span, 0.0, 1.0);
    return FMath::Clamp(FMath::Lerp(1.0, P.HotGrip, T), P.HotGrip, 1.0);
}

double EvaluateThreePhaseGt3WearFactor(double Wear, double WearGripLoss)
{
    const double W = FMath::Clamp(FiniteOr(Wear, 0.0), 0.0, 1.0);
    if (W <= Constants::Gt3WearPhase1End)
    {
        return 1.0;
    }
    const double Loss = FMath::Max(0.0, FiniteOr(WearGripLoss, Constants::DefaultWearGripLoss));
    const double EndGrip = FMath::Clamp(1.0 - Loss, Constants::MinWearGripFloor, 1.0);
    const double PlateauEndGrip = FMath::Max(EndGrip, Constants::Gt3WearPhase2EndGrip);
    const double Phase2Span = Constants::Gt3WearPhase2End - Constants::Gt3WearPhase1End;
    if (W <= Constants::Gt3WearPhase2End)
    {
        const double T = (W - Constants::Gt3WearPhase1End) / Phase2Span;
        return FMath::Lerp(1.0, PlateauEndGrip, T);
    }
    // Phase III [0.65, 1.00]: C1 cubic Hermite matching Phase II slope at Wear = 0.65
    // and landing smoothly at EndGrip (0.750 for default 0.25 WearGripLoss) with zero slope at Wear = 1.0.
    const double Phase3Span = 1.0 - Constants::Gt3WearPhase2End;
    const double U = FMath::Clamp((W - Constants::Gt3WearPhase2End) / Phase3Span, 0.0, 1.0);
    const double Drop = PlateauEndGrip - EndGrip;
    const double Phase2Slope = (PlateauEndGrip - 1.0) / Phase2Span;
    const double M0 = FMath::Clamp(Phase2Slope * Phase3Span, -3.0 * Drop, 0.0);
    const double U2 = U * U;
    const double U3 = U2 * U;
    const double H00 = 2.0 * U3 - 3.0 * U2 + 1.0;
    const double H10 = U3 - 2.0 * U2 + U;
    const double H01 = -2.0 * U3 + 3.0 * U2;
    return FMath::Clamp(H00 * PlateauEndGrip + H10 * M0 + H01 * EndGrip, EndGrip, PlateauEndGrip);
}

double EvaluateGt3DheOverheatWearMult(double TreadC, double MaxMult)
{
    const double SafeMax = FMath::Max(1.0, FiniteOr(MaxMult, Constants::Gt3DheOverheatWearMaxMult));
    if (!FMath::IsFinite(TreadC) || TreadC <= Constants::Gt3DheOverheatWearStartC || SafeMax <= 1.0)
    {
        return 1.0;
    }
    const double SpanC = FMath::Max(1.0, Constants::Gt3DheOverheatWearFullC - Constants::Gt3DheOverheatWearStartC);
    const double Frac = FMath::Clamp((TreadC - Constants::Gt3DheOverheatWearStartC) / SpanC, 0.0, 1.0);
    return FMath::Lerp(1.0, SafeMax, Frac);
}

double WearGripScale(const FTireState& State, const FParams& P)
{
    const double Wear = FMath::Clamp(FiniteOr(State.Wear, 0.0), 0.0, 1.0);
    const double Grain = FMath::Clamp(FiniteOr(State.Grain, 0.0), 0.0, 1.0);
    const double Cycles = double(FMath::Max(0, State.HeatCycles));
    const double BaseWearFactor = P.bUseThreePhaseGt3WearCurve
        ? EvaluateThreePhaseGt3WearFactor(Wear, P.WearGripLoss)
        : (1.0 - FMath::Max(0.0, P.WearGripLoss) * Wear);
    const double Factor = BaseWearFactor
        - FMath::Max(0.0, P.GrainGripLoss) * Grain
        - FMath::Max(0.0, P.HeatCycleGripLoss) * Cycles;
    return FMath::Clamp(Factor, FMath::Clamp(P.MinWearGripScale, Constants::MinWearGripFloor, 1.0), 1.0);
}

double PressureGripScale(double PressureKPa, const FParams& P)
{
    if (!FMath::IsFinite(PressureKPa) || !(PressureKPa > 0.0)) return 1.0;
    const double Ref = FMath::Max(P.PressureOptimalKPa, 1.0);
    const double Dev = (PressureKPa - Ref) / Ref;
    return FMath::Clamp(
        1.0 - FMath::Max(0.0, P.PressureGripSensitivity) * Dev * Dev,
        Constants::MinPressureGripScale, 1.0);
}

void InitState(FTireState& State, const FParams& P, double TreadC)
{
    State = FTireState{};
    State.TreadC = FMath::IsFinite(TreadC) && TreadC >= 0.0
        ? FMath::Clamp(TreadC, P.MinTreadC, P.MaxTreadC)
        : FMath::Clamp(P.OptimalTempC - Constants::DefaultInitBelowOptC, P.ColdTempC, P.WindowHighC);
    State.CarcassC = State.TreadC;
    State.GasRimC = State.TreadC;
    State.ColdPressureKPa = P.ColdPressureKPa;
    State.PressureKPa = State.ColdPressureKPa * (State.TreadC + KelvinOffsetC)
        / FMath::Max(1.0, P.AmbientC + KelvinOffsetC);
    State.bInitialized = false;
    State.bWasHot = State.TreadC >= P.WindowLowC;
    State.LastThermalScale = ThermalGripScale(State.TreadC, P);
    State.LastWearScale = 1.0;
}

void ResetState(FTireState& State, const FParams& P)
{
    InitState(State, P);
}

void InitWheelState(FWheelDynamicsState& State, const FParams& P, double SpeedMps, double RadiusM)
{
    State = FWheelDynamicsState{};
    InitState(State.Tire, P);
    if (RadiusM > Constants::MinValidRadiusM && FMath::IsFinite(SpeedMps))
        State.Omega = SpeedMps / RadiusM;
    else
        State.Omega = 0.0;
}

FOutputs Evaluate(const FInputs& In, const FParams& P, ECombinedMode Mode)
{
    return EvaluateInternal(In, P, Mode, 1.0, 1.0, 1.0);
}

FOutputs EvaluateSteadyWithState(const FTireState& State, const FInputs& In,
    const FParams& P, ECombinedMode Mode)
{
    const double Thermal = ThermalGripScale(State.TreadC, P);
    const double Wear = WearGripScale(State, P);
    const double Pressure = PressureGripScale(State.PressureKPa, P);
    FInputs Eff = In;
    if (State.bInitialized)
    {
        Eff.SlipRatio = State.RelaxKappa;
        Eff.SlipAngle = State.RelaxAlpha;
    }
    FOutputs O = EvaluateInternal(Eff, P, Mode, Thermal, Wear, Pressure);
    O.SlipRatioRelaxed = Eff.SlipRatio;
    O.SlipAngleRelaxed = Eff.SlipAngle;
    return O;
}

FOutputs EvaluateStateful(FTireState& State, const FInputs& In, const FParams& P,
    ECombinedMode Mode, double Dt)
{
    if (!FMath::IsFinite(Dt) || !(Dt > 0.0))
    {
        return EvaluateSteadyWithState(State, In, P, Mode);
    }

    UpdateRelaxation(State, In, P, Dt);

    const double Thermal = ThermalGripScale(State.TreadC, P);
    const double Wear = WearGripScale(State, P);
    const double Pressure = PressureGripScale(State.PressureKPa, P);

    FInputs Eff = In;
    Eff.LoadN = FiniteOr(In.LoadN, 0.0);
    Eff.ForwardSpeed = FiniteOr(In.ForwardSpeed, 0.0);
    Eff.SlipRatio = State.RelaxKappa;
    Eff.SlipAngle = State.RelaxAlpha;

    FOutputs O = EvaluateInternal(Eff, P, Mode, Thermal, Wear, Pressure);
    O.SlipRatioRelaxed = State.RelaxKappa;
    O.SlipAngleRelaxed = State.RelaxAlpha;

    UpdateThermalWear(State, Eff, O, P, Dt);
    State.LastThermalScale = Thermal;
    State.LastWearScale = Wear;
    return O;
}

void StepState(FTireState& State, const FInputs& In, const FOutputs& Out,
    const FParams& P, double Dt)
{
    if (!FMath::IsFinite(Dt) || !(Dt > 0.0)) return;
    UpdateRelaxation(State, In, P, Dt);
    UpdateThermalWear(State, In, Out, P, Dt);
}

void StepConditionOnly(FTireState& State, double SlipPowerW, double EffectiveTreadC,
    const FParams& P, double Dt, double WearRateMultiplier, bool bAdvanceWear)
{
    if (!FMath::IsFinite(Dt) || !(Dt > 0.0)) return;

    const double Power = FMath::Max(0.0, FiniteOr(SlipPowerW, 0.0));
    const double Tt = FMath::Clamp(FiniteOr(EffectiveTreadC, P.OptimalTempC), P.MinTreadC, P.MaxTreadC);
    double EffWearRatePerMJ = 0.0;
    if (bAdvanceWear)
    {
        const double RawWearMult = FMath::Max(0.0, FiniteOr(WearRateMultiplier, 1.0));
        double EffWearMult = RawWearMult;
        if (P.bUseThreePhaseGt3WearCurve && RawWearMult > 0.0)
        {
            // Smooth C0 linear overheat wear ramp for dry Pirelli DHE above 108 C -> 130 C (1.0x -> 2.4x; 2.08x at 125 C).
            const double PeakMult = (RawWearMult > Constants::OverheatMultActiveThreshold)
                ? RawWearMult
                : Constants::Gt3DheOverheatWearMaxMult;
            EffWearMult = EvaluateGt3DheOverheatWearMult(Tt, PeakMult);
        }
        EffWearRatePerMJ = FMath::Max(0.0, P.WearRatePerMJ) * EffWearMult;
    }

    const double EnergyJ = Power * Dt;
    State.AccumulatedSlipEnergyJ += EnergyJ;
    State.AgeSeconds += Dt;
    const double EnergyMJ = EnergyJ / Constants::JoulesPerMegajoule;

    if (EnergyMJ > 0.0)
    {
        if (bAdvanceWear)
        {
            State.Wear = FMath::Clamp(State.Wear + EnergyMJ * EffWearRatePerMJ, 0.0, 1.0);
        }
        if (Tt < P.WindowLowC && Power > P.GrainColdPowerW)
        {
            State.Grain = FMath::Clamp(State.Grain + EnergyMJ * FMath::Max(0.0, P.GrainColdRatePerMJ), 0.0, 1.0);
        }
    }
    if (Tt >= P.WindowLowC && Tt <= P.WindowHighC && State.Grain > 0.0)
    {
        State.Grain = FMath::Clamp(State.Grain - FMath::Max(0.0, P.GrainRecoveryPerS) * Dt, 0.0, 1.0);
    }

    if (Tt >= P.WindowLowC && !State.bWasHot)
    {
        State.bWasHot = true;
        State.HeatCycles += 1;
        if (bAdvanceWear)
        {
            State.Wear = FMath::Clamp(State.Wear + FMath::Max(0.0, P.HeatCycleWear), 0.0, 1.0);
        }
    }
    else if (Tt < P.HotResetC)
    {
        State.bWasHot = false;
    }

    State.LastWearScale = WearGripScale(State, P);
}

void CombinedForcesRequest(double GripN, double Qy, double FxRequest,
    double& Qx, double& Fx, double& Fy, double& G, const FParams& P)
{
    Qx = Fx = Fy = G = 0.0;
    if (!(GripN > 0.0) || !FMath::IsFinite(GripN) || !FMath::IsFinite(Qy) || !FMath::IsFinite(FxRequest))
    {
        Qx = 0.0;
        return;
    }
    const double Sign = FxRequest >= 0.0 ? 1.0 : -1.0;
    const double Target = FMath::Abs(FxRequest);
    if (FMath::Abs(Qy) < Constants::ZeroSlipEps)
    {
        const double Y = FMath::Clamp(Target / GripN, 0.0, 1.0);
        G = Y;
        Fx = Sign * Y * GripN;
        Fy = 0.0;
        Qx = Sign * (Y >= 1.0 ? 1.0 : 1.0 - FMath::Pow(1.0 - Y, 1.0 / Constants::CubicLinearSlopeCoeff));
        return;
    }
    const double S = SlipShape(FMath::Abs(Qy), P);
    const double Cap = GripN * FMath::Sqrt(FMath::Max(0.0, 1.0 - S * S));
    const double MagFx = FMath::Min(Target, Cap);
    Fx = Sign * MagFx;
    Fy = GripN * S * SignOf(Qy);
    Qx = Sign * MagFx / FMath::Max(Constants::ZeroSlipEps, GripN);
    G = FMath::Sqrt(Fx * Fx + Fy * Fy) / GripN;
}

FOutputs StepWheel(FWheelDynamicsState& State, double InertiaKgM2, double RadiusM,
    const FInputs& In, double DriveTorqueNm, double BrakeTorqueNm,
    const FParams& P, ECombinedMode Mode, double Dt)
{
    FOutputs Zero;
    if (!FMath::IsFinite(Dt) || !(Dt > 0.0) || !FMath::IsFinite(RadiusM) || RadiusM <= Constants::MinValidRadiusM)
        return Zero;
    const double Radius = FMath::Clamp(RadiusM, Constants::WheelMinRadiusM, Constants::WheelMaxRadiusM);
    const double Inertia = FMath::Max(
        FMath::Abs(FiniteOr(InertiaKgM2, Constants::WheelDefaultInertiaKgM2)), Constants::WheelMinInertiaKgM2);
    const double Drive = FiniteOr(DriveTorqueNm, 0.0);
    const double Brake = FMath::Max(0.0, FiniteOr(BrakeTorqueNm, 0.0));
    const double V = FiniteOr(In.ForwardSpeed, 0.0);
    const double Denom = FMath::Max(FMath::Abs(V), FMath::Max(P.SlipSpeedFloorMps, Constants::MinSpeedDenomFloorMps));
    const double MaxKappa = FMath::Max(P.MaxSlipRatio, Constants::MinSlipClampParam);

    double Omega = FiniteOr(State.Omega, 0.0);
    const double StartOmega = Omega;
    const int32 SubSteps = FMath::Clamp(
        FMath::CeilToInt32(Dt / Constants::WheelMaxSubstepDtS), 1, Constants::WheelMaxSubsteps);
    const double H = Dt / double(SubSteps);
    FInputs SubIn = In;
    SubIn.LoadN = FiniteOr(In.LoadN, 0.0);
    SubIn.ForwardSpeed = V;

    for (int32 K = 0; K < SubSteps; ++K)
    {
        const double X = FMath::Clamp((Omega * Radius - V) / Denom, -MaxKappa, MaxKappa);
        SubIn.SlipRatio = X;
        FOutputs Force = EvaluateStateful(State.Tire, SubIn, P, Mode, H);
        const double Fx = FMath::IsFinite(Force.Fx) ? Force.Fx : 0.0;
        // Brake torque always opposes wheel rotation; at zero speed it holds
        // the wheel against forward rotation.
        const double BrakeDir = Omega < -Constants::BrakeOmegaSignEpsRadS ? -1.0 : 1.0;
        const double RollingTorque = -SignOf(Omega) * FMath::Abs(Force.RollingResistanceN) * Radius;
        const double NetTorque = Drive - BrakeDir * Brake - Fx * Radius + RollingTorque;
        // Backward-Euler damping of the rising tire slope keeps the stiff
        // wheel/tire pair stable even at 30 Hz outer steps.
        const double KLong = FMath::Max(0.0, Force.LongitudinalStiffnessNPerKappa);
        const double Slope = FMath::Abs(X) <= FMath::Max(P.PeakSlipRatio, Constants::MinSlopePeakRatio) * Constants::WheelSlopeBandMult
            ? (KLong / Denom)
            : 0.0;
        const double Damp = FMath::Max(Constants::WheelMinDampingFactor, 1.0 + (H / Inertia) * Radius * Radius * Slope);
        double Candidate = Omega + (H / Inertia) * NetTorque / Damp;
        if (!FMath::IsFinite(Candidate)) Candidate = 0.0;
        if (Brake > 0.0 && (Candidate * BrakeDir < 0.0 || Omega * Candidate < 0.0))
        {
            Candidate = 0.0;
            State.bLocked = true;
        }
        else if (FMath::Abs(Candidate) > Constants::ZeroSlipEps)
        {
            State.bLocked = false;
        }
        Omega = Candidate;
    }

    State.Omega = Omega;
    State.WheelAngleRad += Omega * Dt;

    const double KFinal = FMath::Clamp((Omega * Radius - V) / Denom, -MaxKappa, MaxKappa);
    FInputs FinalIn = In;
    FinalIn.SlipRatio = KFinal;
    FOutputs Out = EvaluateSteadyWithState(State.Tire, FinalIn, P, Mode);
    Out.SlipRatioMeasured = KFinal;
    Out.WheelOmegaRad = Omega;
    Out.WheelAngularAccel = (Omega - StartOmega) / Dt;
    Out.BrakeTorqueNm = Brake;
    Out.bWheelLocked = State.bLocked;
    return Out;
}
}
