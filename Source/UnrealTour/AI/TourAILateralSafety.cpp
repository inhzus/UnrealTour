#include "TourAILateralSafety.h"
#include "TourAICircuitTopology.h"
#include "TourAISpatialField.h"
#include "../TourRacingDriver.h"

namespace TourAI
{
namespace LateralSafetyDetail
{
    inline FVector2D RightNormal2D(FVector2D T) { return FVector2D(-T.Y, T.X); }

    // Numerically stable C^inf softplus_eps(u) = eps * ln(1 + exp(u / eps)).
    inline double SoftplusEps(double U, double Eps)
    {
        const double SafeEps = FMath::Max(1.e-4, Eps);
        const double Z = U / SafeEps;
        if (Z > 24.0) return U;
        if (Z < -24.0) return 0.0;
        return SafeEps * FMath::Loge(1.0 + FMath::Exp(Z));
    }

    // C^1 smooth symmetric saturation inside [-Limit, +Limit] with zero interior distortion below KneeFrac * Limit.
    inline double SmoothSatSymmetric(double Value, double Limit, double KneeFrac = 0.85)
    {
        const double SafeLim = FMath::Max(1.e-4, Limit);
        const double AbsV = FMath::Abs(Value);
        const double Knee = SafeLim * FMath::Clamp(KneeFrac, 0.1, 0.98);
        if (AbsV <= Knee) return Value;
        const double Band = FMath::Max(1.e-4, SafeLim - Knee);
        const double SatMag = Knee + Band * FMath::Tanh((AbsV - Knee) / Band);
        return (Value >= 0.0) ? SatMag : -SatMag;
    }

    inline double SamplePlanOffInterpM(const TourDrive::FRoute& Line,
        const TourBrakePlanner::FRouteBrakePlan& SharedPlan, double AlongCm)
    {
        const int32 NS = SharedPlan.Samples.Num();
        if (NS < 2 || Line.Length <= 0.0) return 0.0;
        const double WrappedCm = FMath::Fmod(FMath::Fmod(AlongCm, Line.Length) + Line.Length, Line.Length);
        const int32 Idx = FMath::Clamp(Algo::UpperBound(Line.Stations, WrappedCm) - 1, 0, NS - 1);
        const int32 Next = (Idx + 1) % NS;
        const double SegCm = Line.Stations[Idx + 1] - Line.Stations[Idx];
        const double Frac = (Next == 0 && WrappedCm == 0.0) ? 1.0
            : FMath::Clamp((WrappedCm - Line.Stations[Idx]) / FMath::Max(1.0, SegCm), 0.0, 1.0);
        return FMath::Lerp(SharedPlan.Samples[Idx].LateralOffsetM, SharedPlan.Samples[Next].LateralOffsetM, Frac);
    }

    inline double SampleHalfWidthInterpM(const TourDrive::FRoute& Line,
        const TArray<double>* CenterHalfWidthsM, double AlongCm)
    {
        if (!CenterHalfWidthsM || CenterHalfWidthsM->Num() < 2 || Line.Length <= 0.0)
            return Line.HalfWidth * 0.01;
        const int32 N = CenterHalfWidthsM->Num();
        const double WrappedCm = FMath::Fmod(FMath::Fmod(AlongCm, Line.Length) + Line.Length, Line.Length);
        const int32 Idx = FMath::Clamp(Algo::UpperBound(Line.Stations, WrappedCm) - 1, 0, N - 1);
        const int32 Next = (Idx + 1) % N;
        const double SegCm = Line.Stations[Idx + 1] - Line.Stations[Idx];
        const double Frac = (Next == 0 && WrappedCm == 0.0) ? 1.0
            : FMath::Clamp((WrappedCm - Line.Stations[Idx]) / FMath::Max(1.0, SegCm), 0.0, 1.0);
        return FMath::Lerp((*CenterHalfWidthsM)[Idx], (*CenterHalfWidthsM)[Next], Frac);
    }

    inline double SampleSignedCurvatureAtAlongCm(const TourDrive::FRoute& Line,
        const TArray<double>& SignedCurvature, double AlongCm)
    {
        const int32 N = SignedCurvature.Num();
        if (N < 3 || Line.Length <= 0.0) return 0.0;
        const double TargetCm = FMath::Fmod(FMath::Fmod(AlongCm, Line.Length) + Line.Length, Line.Length);
        const int32 Idx = FMath::Clamp(Algo::UpperBound(Line.Stations, TargetCm) - 1, 0, N - 1);
        const int32 Next = (Idx + 1) % N;
        const double SegCm = FMath::Max(1.0, Line.Stations[Idx + 1] - Line.Stations[Idx]);
        const double Frac = FMath::Clamp((TargetCm - Line.Stations[Idx]) / SegCm, 0.0, 1.0);
        return FMath::Lerp(SignedCurvature[Idx], SignedCurvature[Next], Frac);
    }

    inline double SampleCenterRoadCurvInterp(const TourDrive::FRoute& CenterLine, double AlongCm)
    {
        const int32 N = CenterLine.Points.Num() - 1;
        if (N < 4 || CenterLine.Length <= 1.0) return 0.0;
        const double WrappedCm = FMath::Fmod(FMath::Fmod(AlongCm, CenterLine.Length) + CenterLine.Length, CenterLine.Length);
        const int32 Idx = FMath::Clamp(Algo::UpperBound(CenterLine.Stations, WrappedCm) - 1, 0, N - 1);
        const int32 Next = (Idx + 1) % N;
        const double SegCm = FMath::Max(1.0, CenterLine.Stations[Idx + 1] - CenterLine.Stations[Idx]);
        const double Frac = FMath::Clamp((WrappedCm - CenterLine.Stations[Idx]) / SegCm, 0.0, 1.0);
        return FMath::Lerp(CenterLine.SignedCurvatureAtEdge(Idx), CenterLine.SignedCurvatureAtEdge(Next), Frac);
    }

    // Reconstruct exact geometric track-centerline point P_center(s) from racing line Line.At(s)
    // and continuous centerline offset n_plan(s) = SharedPlan.Samples.LateralOffsetM.
    inline FVector2D SampleCenterPointCm(const TourDrive::FRoute& Line,
        const TourBrakePlanner::FRouteBrakePlan& SharedPlan, double AlongCm)
    {
        const FVector2D LinePt = Line.At(AlongCm);
        const FVector2D LineT = (Line.At(AlongCm + 200.0) - Line.At(AlongCm - 200.0)).GetSafeNormal();
        const FVector2D LineR = RightNormal2D(LineT);
        const double PlanOffM = SamplePlanOffInterpM(Line, SharedPlan, AlongCm);
        const double PlanSlope = (SamplePlanOffInterpM(Line, SharedPlan, AlongCm + 400.0)
            - SamplePlanOffInterpM(Line, SharedPlan, AlongCm - 400.0)) / 8.0;
        const double Theta = FMath::Atan(PlanSlope);
        const FVector2D CenterR = LineR * FMath::Cos(Theta) + LineT * FMath::Sin(Theta);
        return LinePt - CenterR * (PlanOffM * 100.0);
    }

    // Exact signed Menger curvature of the track centerline at AlongCm (+ = right turn, 1/m).
    // Strictly 0.000000 on straightaways regardless of racing-line diagonal swings!
    inline double SampleRoadCurvAtAlongCm(const TourDrive::FRoute& Line,
        const TourBrakePlanner::FRouteBrakePlan& SharedPlan, double AlongCm, FVector2D* OutCenterTangent = nullptr)
    {
        constexpr double StepCm = 600.0; // 6.0 m stencil
        const FVector2D Pm = SampleCenterPointCm(Line, SharedPlan, AlongCm - StepCm);
        const FVector2D P0 = SampleCenterPointCm(Line, SharedPlan, AlongCm);
        const FVector2D Pp = SampleCenterPointCm(Line, SharedPlan, AlongCm + StepCm);
        const FVector2D A = (P0 - Pm) * 0.01;
        const FVector2D B = (Pp - P0) * 0.01;
        const FVector2D C = (Pp - Pm) * 0.01;
        if (OutCenterTangent)
        {
            *OutCenterTangent = C.GetSafeNormal();
        }
        const double Denom = A.Size() * B.Size() * C.Size();
        if (Denom < 1.e-6) return 0.0;
        return (2.0 * FVector2D::CrossProduct(A, B)) / Denom;
    }
}

double FTourAILateralSafety::ComputeCornerEdgeMarginM(
    double SpeedMps,
    double AbsCurvInvM,
    bool bRelativeOffsetMode)
{
    const FLateralSafetyConfig& C = LatSafetyCfg;
    using namespace TourDrive::LateralControlCalibration;
    const double K = FMath::Abs(AbsCurvInvM);
    const double HairpinBlend = SmoothStepRange(HairpinCurvatureThresholdInvM, HairpinCurvatureThresholdInvM + C.HairpinCurvSpanInvM, K);

    if (bRelativeOffsetMode)
    {
        const double BaseRel = (SpeedMps > C.RelativeSweeperSpeedMps && K > C.SweeperCurvStartInvM)
            ? HighSpeedSweeperRelativeEdgeMarginM
            : RelativeRacecraftEdgeMarginM;
        return FMath::Max(BaseRel, FMath::Lerp(BaseRel, HairpinRacecraftEdgeMarginM, HairpinBlend));
    }

    const double CornerBlend = SmoothStepRange(C.CornerCurvStartInvM, C.CornerCurvFullInvM, K);
    const double SweeperBlend = SmoothStepRange(C.SweeperSpeedStartMps, C.SweeperSpeedFullMps, SpeedMps)
        * SmoothStepRange(C.SweeperCurvStartInvM, C.SweeperCurvFullInvM, K);
    const double BaseMargin = FMath::Lerp(StraightRacecraftEdgeMarginM, CornerRacecraftEdgeMarginM, CornerBlend);
    const double HairpinMargin = FMath::Lerp(BaseMargin, HairpinRacecraftEdgeMarginM, HairpinBlend);
    return FMath::Max(HairpinMargin, FMath::Lerp(BaseMargin, HighSpeedSweeperRelativeEdgeMarginM, SweeperBlend));
}

double FTourAILateralSafety::ComputeCornerSafeCorridorM(
    double TrackHalfWidthM,
    double CarHalfWidthM,
    double SpeedMps,
    double AbsCurvInvM,
    bool bRelativeOffsetMode)
{
    const double EdgeMarginM = ComputeCornerEdgeMarginM(SpeedMps, AbsCurvInvM, bRelativeOffsetMode);
    return FTourAISpatialField::ComputeLegalSafeHalfWidthM(TrackHalfWidthM, CarHalfWidthM, EdgeMarginM);
}

double FTourAILateralSafety::ComputeYawProjectedHalfWidthM(
    double HeadingYawRad,
    double CarHalfWidthM,
    double HalfTrackM,
    double TireTreadHalfM,
    double FrontAxleM,
    double RearAxleM)
{
    const double ClampedPsi = FMath::Clamp(FMath::Abs(HeadingYawRad), 0.0, LatSafetyCfg.MaxYawProjClampRad);
    const double SafeTrackTire = FMath::Max(0.5, HalfTrackM + TireTreadHalfM);
    const double MaxLeverM = FMath::Max(0.5, FMath::Max(FrontAxleM, RearAxleM));
    const double WEffYaw = SafeTrackTire * FMath::Cos(ClampedPsi) + MaxLeverM * FMath::Sin(ClampedPsi);
    return FMath::Max(CarHalfWidthM, WEffYaw);
}

double FTourAILateralSafety::ComputeLateralStopLookaheadM(
    double CenterLatM,
    double LatVelMps,
    double SpeedMps,
    double AvailLatAccelMps2)
{
    const double OutwardSign = (CenterLatM >= 0.0) ? +1.0 : -1.0;
    const double OutwardVelMps = FMath::Max(0.0, OutwardSign * LatVelMps);
    if (OutwardVelMps <= 1.e-4 || SpeedMps <= 1.0) return 0.0;
    const double SafeAy = FMath::Max(5.0, AvailLatAccelMps2);
    return FMath::Clamp((SpeedMps * OutwardVelMps) / SafeAy, 0.0, LatSafetyCfg.MaxStopWidthLookaheadM);
}

double FTourAILateralSafety::ComputeFourWheelYawBarrier(
    double CenterLatM,
    double LatVelMps,
    double HeadingYawRad,
    double LookaheadTrackHalfWidthM,
    double CarHalfWidthM,
    double HalfTrackM,
    double TireTreadHalfM,
    double FrontAxleM,
    double RearAxleM,
    double MarginM,
    double AvailLatAccelMps2)
{
    const double WEff = ComputeYawProjectedHalfWidthM(
        HeadingYawRad, CarHalfWidthM, HalfTrackM, TireTreadHalfM, FrontAxleM, RearAxleM);
    return FTourAISafetyCBF::ComputeTrackBoundaryBarrier(
        CenterLatM, LatVelMps, LookaheadTrackHalfWidthM, WEff, MarginM, AvailLatAccelMps2);
}

FSmoothCbfOutput FTourAILateralSafety::SolveSmoothCbfQp(const FSmoothCbfInput& In)
{
    using namespace LateralSafetyDetail;
    const FLateralSafetyConfig& C = LatSafetyCfg;

    FSmoothCbfOutput Out;
    Out.SafeCurvInvM = In.NominalCurvInvM;

    // 1. C^1 continuous 4-wheel yaw-projected half-width (zero boolean bUseYawProj switch!).
    const double YawW = FMath::Clamp(In.YawProjWeight, 0.0, 1.0);
    const double EnvW = FMath::Clamp(In.CbfEnvelopeWeight, 0.0, 1.0);
    const double RawYawHalfWM = ComputeYawProjectedHalfWidthM(
        In.HeadingTrackYawRad, In.CarHalfWidthM, In.HalfTrackM, In.TireTreadHalfM, In.FrontAxleM, In.RearAxleM);
    const double EffCarHalfWM = In.CarHalfWidthM + YawW * (RawYawHalfWM - In.CarHalfWidthM);
    const double YawExcessM = FMath::Max(0.0, EffCarHalfWM - In.CarHalfWidthM);
    const double EffMarginRM = FMath::Max(TourDrive::LateralControlCalibration::FreeAirSteerGuardInwardMarginM,
        In.MarginRightM - 0.35 * YawExcessM);
    const double EffMarginLM = FMath::Max(TourDrive::LateralControlCalibration::FreeAirSteerGuardInwardMarginM,
        In.MarginLeftM - 0.35 * YawExcessM);
    Out.YawProjectedHalfWidthM = EffCarHalfWM;

    // 2. Globally C^1 two-sided HO-CBF white-line barriers h_R(n, n_dot, psi) and h_L(n, n_dot, psi).
    //    Separating right (+n) and left (-n) eliminates sgn(n) & |n| discontinuities completely!
    const double AyRec = FMath::Max(3.0, In.AvailRecoveryAccelMps2);
    const double TauB = C.SmoothCbfTauS;
    const double NDotPos = FMath::Max(0.0, In.CenterLatVelMps);
    const double NDotNeg = FMath::Max(0.0, -In.CenterLatVelMps);
    const double LimRightM = FMath::Max(0.5, In.TrackHalfWidthRightM - EffCarHalfWM - EffMarginRM);
    const double LimLeftM  = FMath::Max(0.5, In.TrackHalfWidthLeftM  - EffCarHalfWM - EffMarginLM);

    const double HR = (LimRightM - In.CenterLatM) - TauB * In.CenterLatVelMps - (NDotPos * NDotPos) / (2.0 * AyRec);
    const double HL = (LimLeftM  + In.CenterLatM) + TauB * In.CenterLatVelMps - (NDotNeg * NDotNeg) / (2.0 * AyRec);
    Out.BarrierRightM = HR;
    Out.BarrierLeftM = HL;
    Out.MinBarrierM = FMath::Min(HR, HL);

    if (EnvW <= 1.e-9)
    {
        return Out;
    }

    // 3. Globally C^inf class-K function:
    //    alpha(h) = gamma_1 * h - gamma_2 * (softplus_eps(-h) - eps * ln(2))
    //    Strictly increasing, alpha(0) = 0, gentle slope gamma_1 inside, firm slope (gamma_1 + gamma_2) on breach.
    const double Eps = C.SmoothCbfSoftplusEpsM;
    const double SpZero = Eps * 0.6931471805599453; // eps * ln(2)
    const double AlphaR = C.SmoothCbfGamma1PerS * HR - C.SmoothCbfGamma2PerS * (SoftplusEps(-HR, Eps) - SpZero);
    const double AlphaL = C.SmoothCbfGamma1PerS * HL - C.SmoothCbfGamma2PerS * (SoftplusEps(-HL, Eps) - SpZero);

    // 4. Exact ~15-FLOP closed-form 1D Smooth-CBF-QP on curvature kappa_cmd:
    //    h_dot_R = -n_dot - (tau_b + n_dot_+/a_y) * v^2 * (kappa - kappa_road) >= -alpha(h_R)
    //    h_dot_L = +n_dot + (tau_b + n_dot_-/a_y) * v^2 * (kappa - kappa_road) >= -alpha(h_L)
    const double V2 = FMath::Max(36.0, In.SpeedMps * In.SpeedMps);
    const double GR = TauB + NDotPos / AyRec;
    const double GL = TauB + NDotNeg / AyRec;
    const double KMaxFric = FMath::Min(FMath::Max(0.02, In.SteerMaxCurvInvM),
        FMath::Max(FMath::Max(3.0, In.PeakLatAccelMps2) / V2, FMath::Abs(In.RoadCurvInvM)));

    const double KUpperRaw = In.RoadCurvInvM + (AlphaR - In.CenterLatVelMps) / (GR * V2);
    const double KLowerRaw = In.RoadCurvInvM - (AlphaL + In.CenterLatVelMps) / (GL * V2);
    const double KHi = FMath::Max(-KMaxFric, KUpperRaw);
    const double KLo = FMath::Min(+KMaxFric, KLowerRaw);

    const double KQp = (KLo > KHi)
        ? (0.5 * (KLo + KHi))
        : FMath::Clamp(In.NominalCurvInvM, KLo, KHi);

    Out.SafeCurvInvM = In.NominalCurvInvM + EnvW * (KQp - In.NominalCurvInvM);
    Out.CurvDeltaInvM = Out.SafeCurvInvM - In.NominalCurvInvM;

    // 5. Continuous C^1 throttle & rear-slip-safe brake floor on asphalt white-line breach
    //    OR when the 1D Smooth-CBF-QP saturates the tire friction circle (AyDeficitMps2 > 0).
    const double KDeficitInvM = FMath::Max(0.0, FMath::Max(-KMaxFric - KUpperRaw, KLowerRaw - KMaxFric));
    const double AyDeficitMps2 = V2 * KDeficitInvM;
    const double PastRightM = In.CenterLatM - FMath::Max(0.5, In.TrackHalfWidthRightM - In.CarHalfWidthM);
    const double PastLeftM  = -In.CenterLatM - FMath::Max(0.5, In.TrackHalfWidthLeftM  - In.CarHalfWidthM);
    const bool bRightCritical = (PastRightM >= PastLeftM);
    const double PastAsphaltM = bRightCritical ? PastRightM : PastLeftM;
    const double CritSign = bRightCritical ? +1.0 : -1.0;
    const double CritOutVelMps = bRightCritical ? NDotPos : NDotNeg;
    const double CritH = bRightCritical ? HR : HL;
    const bool bOnInsideOfBend = (FMath::Abs(In.RoadCurvInvM) > 0.0020) && ((CritSign * In.RoadCurvInvM) > 0.0);
    const double AbsRearSlip = FMath::Abs(In.RearSlipRad);

    if (bOnInsideOfBend)
    {
        if (PastAsphaltM > 0.45)
        {
            const double RawThr = FMath::Clamp(1.0 - 0.85 * (PastAsphaltM - 0.45), 0.45, 1.0);
            const double GuardedThr = (AbsRearSlip > 0.05) ? FMath::Max(RawThr, 0.85) : RawThr;
            Out.ThrottleScale = FMath::Lerp(1.0, GuardedThr, EnvW);
        }
    }
    else
    {
        const double SpeedGateW = SmoothStepRange(10.0, 18.0, In.SpeedMps);
        const double FricDeficitW = SmoothStepRange(0.5, 4.5, AyDeficitMps2) * SmoothStepRange(0.20, 0.90, CritOutVelMps);
        const double BreachThreatM = FMath::Max(PastAsphaltM,
            FMath::Max(FMath::Max(0.0, -CritH - 0.14) * SmoothStepRange(0.45, 1.10, CritOutVelMps) * 0.65,
                0.70 * FricDeficitW));
        if (BreachThreatM > 0.0 && SpeedGateW > 1.e-4)
        {
            double RawThr = FMath::Clamp(1.0 - 1.25 * BreachThreatM, 0.10, 1.0);
            if (In.SpeedMps > 50.0 && AbsRearSlip > 0.075 && AbsRearSlip < 0.165)
            {
                RawThr = FMath::Max(RawThr, 0.38);
            }
            Out.ThrottleScale = FMath::Lerp(1.0, RawThr, EnvW * SpeedGateW);
        }
        const double BrakeSeverityM = FMath::Max(PastAsphaltM - 0.02,
            FMath::Max(FMath::Max(0.0, -CritH - 0.18) * SmoothStepRange(0.55, 1.20, CritOutVelMps) * 0.80,
                0.55 * FricDeficitW));
        if (BrakeSeverityM > 0.0 && SpeedGateW > 1.e-4)
        {
            const double RearSafeW = 1.0 - SmoothStepRange(0.085, 0.145, AbsRearSlip);
            const double RawBrk = FMath::Clamp(BrakeSeverityM * 0.80, 0.0, 0.55) * RearSafeW;
            Out.BrakeFloor = RawBrk * EnvW * SpeedGateW;
        }
    }

    return Out;
}

FHumanCornerSkillVariance FTourAILateralSafety::ComputeHumanCornerSkillVariance(
    int32 CarIndex,
    uint8 DifficultyTier,
    double StationM,
    double TrackLengthM,
    const FTacticalCircuitGraph* Topology,
    double LocalAbsCurvInvM,
    double PlannedLineLatM,
    double TrackHalfWidthM,
    double CarHalfWidthM,
    bool bSideBySide)
{
    FHumanCornerSkillVariance Out;
    if (DifficultyTier >= 2)
    {
        return Out;
    }

    const FLateralSafetyConfig& C = LatSafetyCfg;
    const bool bLow = (DifficultyTier == 0);
    const double EarlyMinM = bLow ? C.LowEarlyBrakeMinM : C.MedEarlyBrakeMinM;
    const double EarlyMaxM = bLow ? C.LowEarlyBrakeMaxM : C.MedEarlyBrakeMaxM;
    const double ApexMinM  = bLow ? C.LowApexOffsetMinM : C.MedApexOffsetMinM;
    const double ApexMaxM  = bLow ? C.LowApexOffsetMaxM : C.MedApexOffsetMaxM;
    const double ExitMinSc = bLow ? C.LowExitThrottleMin : C.MedExitThrottleMin;
    const double ExitMaxSc = bLow ? C.LowExitThrottleMax : C.MedExitThrottleMax;
    const double WhiteLineSafeBoundM = FMath::Max(0.50, TrackHalfWidthM - CarHalfWidthM - C.HumanWhiteLinePadM);

    if (Topology && Topology->IsValid() && TrackLengthM > 1.0)
    {
        const double WrappedS = WrapStationPositiveM(StationM, TrackLengthM);

        for (const FTacticalCornerNode& Corner : Topology->Corners)
        {
            const double BrakeStartM = WrapStationPositiveM(Corner.BrakePointM - C.HumanBrakeLeadWinM, TrackLengthM);
            const double SpanBrakeToExitM = WrapStationForwardM(BrakeStartM, Corner.ExitStationM, TrackLengthM) + C.HumanExitTrailWinM;
            const double RelFromStartM = WrapStationForwardM(BrakeStartM, WrappedS, TrackLengthM);
            if (RelFromStartM > SpanBrakeToExitM) continue;

            const double UBrake = HashCarCornerUnit(CarIndex, Corner.CornerId, 1u);
            const double UApex  = HashCarCornerUnit(CarIndex, Corner.CornerId, 2u);
            const double USign  = HashCarCornerUnit(CarIndex, Corner.CornerId, 3u);
            const double UExit  = HashCarCornerUnit(CarIndex, Corner.CornerId, 4u);

            Out.ActiveCornerId = Corner.CornerId;
            Out.bInCornerWindow = true;

            const double DistStartToApexM = WrapStationForwardM(BrakeStartM, Corner.ApexStationM, TrackLengthM);
            if (RelFromStartM <= DistStartToApexM)
            {
                const double BrakeEnvW = SmoothStepRange(0.0, C.HumanBrakeLeadWinM, RelFromStartM)
                    * (1.0 - SmoothStepRange(FMath::Max(0.0, DistStartToApexM - 15.0), DistStartToApexM, RelFromStartM));
                Out.EarlyBrakeShiftM = FMath::Lerp(EarlyMinM, EarlyMaxM, UBrake) * BrakeEnvW;
            }

            const double DistStartToEntryM = WrapStationForwardM(BrakeStartM, Corner.EntryStationM, TrackLengthM);
            const double DistStartToExitM  = WrapStationForwardM(BrakeStartM, Corner.ExitStationM, TrackLengthM);
            const double CornerCurvGate = SmoothStepRange(PhysConst.CurvStraightInvM, 0.0050, LocalAbsCurvInvM);
            if (!bSideBySide && CornerCurvGate > 1.e-4 && RelFromStartM >= DistStartToEntryM && RelFromStartM <= DistStartToExitM)
            {
                const double BellW = ((RelFromStartM <= DistStartToApexM)
                    ? SmoothStepRange(DistStartToEntryM, DistStartToApexM, RelFromStartM)
                    : (1.0 - SmoothStepRange(DistStartToApexM, DistStartToExitM, RelFromStartM))) * CornerCurvGate;
                const double MissSign = (USign < C.HumanOutwardBiasProb) ? double(-Corner.TurnSign) : double(Corner.TurnSign);
                const double RawOffM = MissSign * FMath::Lerp(ApexMinM, ApexMaxM, UApex) * BellW;
                const double ClampedTargetLatM = FMath::Clamp(PlannedLineLatM + RawOffM, -WhiteLineSafeBoundM, WhiteLineSafeBoundM);
                Out.ApexOffsetM = ClampedTargetLatM - PlannedLineLatM;
            }

            if (RelFromStartM >= DistStartToApexM && RelFromStartM <= DistStartToExitM + C.HumanExitTrailWinM)
            {
                const double ExitEnvW = SmoothStepRange(DistStartToApexM, DistStartToApexM + 10.0, RelFromStartM)
                    * (1.0 - SmoothStepRange(DistStartToExitM, DistStartToExitM + C.HumanExitTrailWinM, RelFromStartM));
                Out.ExitThrottleScale = FMath::Lerp(1.0, FMath::Lerp(ExitMinSc, ExitMaxSc, UExit), ExitEnvW);
            }
            return Out;
        }
        return Out;
    }

    if (LocalAbsCurvInvM >= 0.0040)
    {
        const int32 PseudoCornerId = int32(FMath::FloorToDouble(FMath::Max(0.0, StationM) / 180.0));
        const double CurvBellW = SmoothStepRange(0.0040, C.CornerCurvFullInvM, LocalAbsCurvInvM);
        const double UBrake = HashCarCornerUnit(CarIndex, PseudoCornerId, 1u);
        const double UApex  = HashCarCornerUnit(CarIndex, PseudoCornerId, 2u);
        const double USign  = HashCarCornerUnit(CarIndex, PseudoCornerId, 3u);
        const double UExit  = HashCarCornerUnit(CarIndex, PseudoCornerId, 4u);
        Out.ActiveCornerId = PseudoCornerId;
        Out.bInCornerWindow = true;
        Out.EarlyBrakeShiftM = FMath::Lerp(EarlyMinM, EarlyMaxM, UBrake) * CurvBellW;
        if (!bSideBySide)
        {
            const double RawOffM = ((USign < 0.5) ? -1.0 : +1.0) * FMath::Lerp(ApexMinM, ApexMaxM, UApex) * CurvBellW;
            const double ClampedTargetLatM = FMath::Clamp(PlannedLineLatM + RawOffM, -WhiteLineSafeBoundM, WhiteLineSafeBoundM);
            Out.ApexOffsetM = ClampedTargetLatM - PlannedLineLatM;
        }
        Out.ExitThrottleScale = FMath::Lerp(1.0, FMath::Lerp(ExitMinSc, ExitMaxSc, UExit), CurvBellW);
    }
    return Out;
}

FLateralControlOutput FTourAILateralSafety::ComputeLateralControl(
    const FLateralControlInput& In,
    FLateralControlState& State)
{
    using namespace TourDrive::LateralControlCalibration;
    using namespace LateralSafetyDetail;

    FLateralControlOutput Out;
    if (!In.Line || !In.SharedPlan || !In.Car || !In.Profile || !In.ActiveRacecraft || !In.SignedCurvature)
    {
        return Out;
    }

    const TourDrive::FRoute& Line = *In.Line;
    const TourBrakePlanner::FRouteBrakePlan& SharedPlan = *In.SharedPlan;
    const TourDrive::FVehicleEnvelope& Car = *In.Car;
    const TourDrive::FAIDifficultyProfile& Profile = *In.Profile;
    const TourDrive::FRacecraftInput& ActiveRacecraft = *In.ActiveRacecraft;
    const TArray<double>& SignedCurvature = *In.SignedCurvature;
    const FLateralSafetyConfig& C = LatSafetyCfg;

    const double SafeDt = In.SafeDt;
    const double V = In.SpeedMps;
    const double MaxOffsetStep = In.LateralOffsetBlendRateMps * SafeDt;
    const int32 N = SharedPlan.Samples.Num();
    const bool bHasPlanSamples = (N >= 3 && N == SignedCurvature.Num());
    const bool bCommandingOffLineCorridor = ActiveRacecraft.bActive && ActiveRacecraft.bUseTrackCenterlineLat && bHasPlanSamples;
    Out.bCommandingOffLineCorridor = bCommandingOffLineCorridor;

    // -------------------------------------------------------------------------
    // 1. Single-Frame Track-Centerline Frenet Reference Trajectory (n_ref, n'_ref, n''_ref)
    //    Replaces the legacy 3-coordinate state machine, ReturnDevM bridge & mode transition LPFs.
    // -------------------------------------------------------------------------
    const double HerePlanOffM = bHasPlanSamples ? SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along) : 0.0;
    const double HereHalfWM = (In.CenterHalfWidthsM && In.CenterHalfWidthsM->IsValidIndex(In.Here.Edge))
        ? (*In.CenterHalfWidthsM)[In.Here.Edge] : (Line.HalfWidth * 0.01);
    const double KNow = bHasPlanSamples ? SampleSignedCurvatureAtAlongCm(Line, SignedCurvature, In.Here.Along) : 0.0;
    Out.KNow = KNow;
    const double HereAheadK = bHasPlanSamples
        ? FMath::Max(FMath::Abs(KNow), FMath::Abs(SampleSignedCurvatureAtAlongCm(Line, SignedCurvature, In.Here.Along + 3000.0)))
        : 0.0;
    const double HereSafeBoundM = ComputeCornerSafeCorridorM(HereHalfWM, Car.HalfWidth, V, HereAheadK, false);

    // Racing line C0 spatial derivatives relative to track centerline (6 m central difference).
    constexpr double PlanDiffStepM = 6.0;
    double PlanSlopeHere = 0.0;
    double PlanCurvHere = 0.0;
    if (bHasPlanSamples && Line.Length > 1.0)
    {
        const double PlanPlusM  = SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along + PlanDiffStepM * 100.0);
        const double PlanMinusM = SamplePlanOffInterpM(Line, SharedPlan, In.Here.Along - PlanDiffStepM * 100.0);
        PlanSlopeHere = (PlanPlusM - PlanMinusM) / (2.0 * PlanDiffStepM);
        PlanCurvHere = FMath::Clamp(
            (PlanPlusM - 2.0 * HerePlanOffM + PlanMinusM) / (PlanDiffStepM * PlanDiffStepM),
            -0.018, 0.018);
    }

    const FVector2D LineRight = RightNormal2D(In.Here.Tangent);
    const double ActualOffFromLineM = ((In.Position - In.Here.Point) | LineRight) * 0.01;
    const bool bHasCenterLine = (In.CenterLine && In.CenterLine->Points.Num() >= 4 && In.CenterLine->Length > 1.0);
    TourDrive::FProjection CenterHere;
    double CurCenterLatM = HerePlanOffM + ActualOffFromLineM;
    if (bHasCenterLine)
    {
        const int32 CenterNear = (In.CenterLine->Points.Num() == Line.Points.Num()) ? In.Here.Edge : INDEX_NONE;
        CenterHere = In.CenterLine->Project(In.Position, CenterNear);
        CurCenterLatM = FVector2D::CrossProduct(CenterHere.Tangent, In.Position - CenterHere.Point) * 0.01;
    }

    const double StationM = In.Here.Along * 0.01;
    State.TotalDistanceM += V * SafeDt;

    const FHumanCornerSkillVariance HumanVar = ComputeHumanCornerSkillVariance(
        In.CarIndex, uint8(Profile.Tier), StationM, Line.Length * 0.01,
        In.CircuitTopology, FMath::Abs(KNow), HerePlanOffM, HereHalfWM, Car.HalfWidth, ActiveRacecraft.bSideBySide);
    const double CornerApexVarianceM = (!bCommandingOffLineCorridor && !ActiveRacecraft.bSideBySide) ? HumanVar.ApexOffsetM : 0.0;
    const double MistakeWideM = (!bCommandingOffLineCorridor && FMath::Abs(ActiveRacecraft.MistakeApexWideOffsetM) > 1.e-4)
        ? FMath::Clamp(ActiveRacecraft.MistakeApexWideOffsetM, -PressureMistakeMaxWideOffsetM, PressureMistakeMaxWideOffsetM)
        : 0.0;
    const double RelTargetOffsetM = In.TargetLateralOffsetM + CornerApexVarianceM + MistakeWideM;

    // Resolve desired centerline coordinate n_des(s).
    double DesiredCenterLatM = HerePlanOffM;
    if (bCommandingOffLineCorridor)
    {
        DesiredCenterLatM = FMath::Clamp(ActiveRacecraft.TargetTrackLateralM, -HereSafeBoundM, HereSafeBoundM);
    }
    else if (FMath::Abs(RelTargetOffsetM) > 1.e-6)
    {
        const double RelMarginM = ComputeCornerEdgeMarginM(V, HereAheadK, true);
        const double RelCapM = FMath::Max(FMath::Max(1.0, HereHalfWM - Car.HalfWidth - RelMarginM), FMath::Abs(HerePlanOffM));
        DesiredCenterLatM = FMath::Clamp(HerePlanOffM + RelTargetOffsetM, -RelCapM, RelCapM);
    }

    // Tick-0 physical centerline seed (eliminates cold-start jump on standing grid & relative offsets).
    if (!In.bHasDriven)
    {
        if (ActiveRacecraft.bActive)
        {
            if (bCommandingOffLineCorridor)
            {
                State.CurrentTrackLateralM = FMath::Clamp(CurCenterLatM, -HereSafeBoundM, HereSafeBoundM);
            }
            else if (FMath::Abs(RelTargetOffsetM) < 0.05 && FMath::Abs(ActualOffFromLineM) <= 0.08)
            {
                State.CurrentTrackLateralM = HerePlanOffM;
            }
            else
            {
                const double SeedCapM = FMath::Max(HereSafeBoundM, FMath::Abs(HerePlanOffM));
                State.CurrentTrackLateralM = FMath::Clamp(CurCenterLatM, -SeedCapM, SeedCapM);
            }
        }
        else
        {
            State.CurrentTrackLateralM = HerePlanOffM;
        }
        State.CurrentLateralOffsetM = State.CurrentTrackLateralM - HerePlanOffM;
        State.RefSlope = bCommandingOffLineCorridor ? 0.0 : PlanSlopeHere;
        State.RefCurvInvM = 0.0;
        State.bHasActiveExecQuintic = false;
    }

    // Physical curvature preview horizon derived from TourAIPhysicsCalibrator tau_lat + steering bandwidth.
    const double TauLatS = (Car.TransientLatTauS > 0.01) ? Car.TransientLatTauS : 0.075;
    const double TauSteerS = 1.0 / FMath::Max(2.0, Profile.SteerBandwidthHz);
    const double FfPreviewM = FMath::Clamp(
        V * (TauLatS + 0.65 * TauSteerS),
        FMath::Max(2.8, 1.15 * In.WheelbaseM),
        FMath::Max(9.5, 3.80 * In.WheelbaseM));

    const double StepDsM = FMath::Max(0.10, FMath::Max(PhysConst.MinSafeSpeedMps, V) * SafeDt);
    double RefSlopeNow = PlanSlopeHere;
    double RefCurvOffsetInvM = 0.0;
    bool bExactNominalC0 = false;

    if (bCommandingOffLineCorridor && ActiveRacecraft.bHasQuinticPoly && ActiveRacecraft.QuinticPoly.LengthM >= 5.0)
    {
        // Seamless C^2 quintic execution directly in centerline Frenet coordinates.
        const bool bUrgentSbs = (In.LateralOffsetBlendRateMps >= 3.8);
        const double DeltaLatM = FMath::Abs(DesiredCenterLatM - State.CurrentTrackLateralM);
        const double ResolveTolM = bUrgentSbs ? 0.35 : 0.45;
        const bool bNeedSolve = !State.bHasActiveExecQuintic
            || (FMath::Abs(DesiredCenterLatM - State.ActiveExecQuinticTargetLatM) > ResolveTolM)
            || (State.ActiveExecQuinticProgressM >= State.ActiveExecQuinticPoly.LengthM && DeltaLatM > 0.06);
        if (bNeedSolve)
        {
            const double SafeSpd = FMath::Max(PhysConst.MinSafeSpeedMps, V);
            const double RateMatchedLenM = 1.875 * DeltaLatM * SafeSpd / FMath::Max(0.5, In.LateralOffsetBlendRateMps);
            const double MinLenM = bUrgentSbs ? 8.0 : 18.0;
            const double PolyLenM = FMath::Clamp(
                FMath::Max(RateMatchedLenM, FMath::Min(ActiveRacecraft.QuinticPoly.LengthM, MinLenM)),
                8.0, 120.0);
            const double InitSlope = FMath::Clamp(State.RefSlope, -0.15, 0.15);
            const double InitCurv = FMath::Clamp(State.RefCurvInvM * 0.75, -0.008, 0.008);
            State.ActiveExecQuinticPoly = FQuinticLateralPoly::Solve(
                State.CurrentTrackLateralM, InitSlope, InitCurv, DesiredCenterLatM, 0.0, PolyLenM);
            State.ActiveExecQuinticProgressM = 0.0;
            State.ActiveExecQuinticTargetLatM = DesiredCenterLatM;
            State.bHasActiveExecQuintic = true;
        }
        State.ActiveExecQuinticProgressM = FMath::Min(
            State.ActiveExecQuinticPoly.LengthM, State.ActiveExecQuinticProgressM + StepDsM);
        const double DsEval = State.ActiveExecQuinticProgressM;
        const double QNextLatM = State.ActiveExecQuinticPoly.EvalPos(DsEval);
        const double QStepM = FMath::Clamp(QNextLatM - State.CurrentTrackLateralM, -MaxOffsetStep, MaxOffsetStep);
        State.CurrentTrackLateralM = FMath::Clamp(State.CurrentTrackLateralM + QStepM, -HereSafeBoundM, HereSafeBoundM);

        const double QSlope = FMath::Clamp(State.ActiveExecQuinticPoly.EvalSlope(DsEval), -0.25, 0.25);
        const double QCurv0   = State.ActiveExecQuinticPoly.EvalCurv(DsEval);
        const double QCurvMid = State.ActiveExecQuinticPoly.EvalCurv(DsEval + 0.5 * FfPreviewM);
        const double QCurvFar = State.ActiveExecQuinticPoly.EvalCurv(DsEval + FfPreviewM);
        const double QCurvPrev = 0.25 * QCurv0 + 0.50 * QCurvMid + 0.25 * QCurvFar;

        State.RefSlope = QSlope;
        State.RefCurvInvM = FMath::Clamp(QCurv0, -0.020, 0.020);
        RefSlopeNow = FMath::Clamp(State.ActiveExecQuinticPoly.EvalSlope(DsEval + 0.25 * FfPreviewM), -0.25, 0.25);
        RefCurvOffsetInvM = FMath::Clamp(QCurvPrev, -0.020, 0.020);
        State.CurrentLateralOffsetM = State.CurrentTrackLateralM - HerePlanOffM;
    }
    else
    {
        State.bHasActiveExecQuintic = false;
        const double OldRefLatM = State.CurrentTrackLateralM;
        if (!bCommandingOffLineCorridor && FMath::Abs(RelTargetOffsetM) < 0.05)
        {
            // Converging smoothly back onto nominal racing line C0 (or already locked on C0 with 0.000 m lag).
            double DevFromPlanM = State.CurrentTrackLateralM - HerePlanOffM;
            const bool bCrossedPlan = (FMath::Abs(DevFromPlanM) > 1.e-6)
                && (DevFromPlanM * ActualOffFromLineM <= 0.0)
                && (FMath::Abs(ActualOffFromLineM) <= 0.65);
            if (FMath::Abs(DevFromPlanM) <= 0.08 || bCrossedPlan)
            {
                State.CurrentTrackLateralM = HerePlanOffM;
                State.CurrentLateralOffsetM = 0.0;
                State.RefSlope = PlanSlopeHere;
                State.RefCurvInvM = 0.0;
                RefSlopeNow = PlanSlopeHere;
                RefCurvOffsetInvM = 0.0;
                bExactNominalC0 = true;
            }
            else
            {
                if ((ActualOffFromLineM * DevFromPlanM > 0.0) && (FMath::Abs(ActualOffFromLineM) < FMath::Abs(DevFromPlanM)))
                {
                    DevFromPlanM = ActualOffFromLineM;
                }
                const double StepBackM = FMath::Clamp(-DevFromPlanM, -MaxOffsetStep, MaxOffsetStep);
                const double NextDevM = DevFromPlanM + StepBackM;
                if ((DevFromPlanM * NextDevM <= 0.0) || (FMath::Abs(NextDevM) <= 0.08))
                {
                    State.CurrentTrackLateralM = HerePlanOffM;
                    State.CurrentLateralOffsetM = 0.0;
                    State.RefSlope = PlanSlopeHere;
                    bExactNominalC0 = true;
                }
                else
                {
                    const double CmdBoundM = FMath::Max(HereSafeBoundM, FMath::Abs(HerePlanOffM));
                    State.CurrentTrackLateralM = FMath::Clamp(HerePlanOffM + NextDevM, -CmdBoundM, CmdBoundM);
                    State.CurrentLateralOffsetM = State.CurrentTrackLateralM - HerePlanOffM;
                    const double ReturnBlend = SmoothStepRange(0.08, 1.0, FMath::Abs(State.CurrentLateralOffsetM));
                    const double RawSlope = FMath::Clamp((State.CurrentTrackLateralM - OldRefLatM) / StepDsM, -0.25, 0.25);
                    State.RefSlope = FMath::Lerp(PlanSlopeHere, RawSlope, ReturnBlend);
                    RefCurvOffsetInvM = FMath::Lerp(PlanCurvHere, 0.0, ReturnBlend);
                }
                State.RefCurvInvM = 0.0;
                RefSlopeNow = State.RefSlope;
            }
        }
        else if (bCommandingOffLineCorridor)
        {
            const double StepM = FMath::Clamp(DesiredCenterLatM - State.CurrentTrackLateralM, -MaxOffsetStep, MaxOffsetStep);
            State.CurrentTrackLateralM = FMath::Clamp(State.CurrentTrackLateralM + StepM, -HereSafeBoundM, HereSafeBoundM);
            State.CurrentLateralOffsetM = State.CurrentTrackLateralM - HerePlanOffM;
            State.RefSlope = FMath::Clamp((State.CurrentTrackLateralM - OldRefLatM) / StepDsM, -0.25, 0.25);
            State.RefCurvInvM = 0.0;
            RefSlopeNow = State.RefSlope;
            RefCurvOffsetInvM = 0.0;
        }
        else
        {
            // Relative offset target (e.g. human apex variance, mistake wide, or explicit lateral offset).
            const double DesiredRelM = DesiredCenterLatM - HerePlanOffM;
            const double RelStepM = FMath::Clamp(DesiredRelM - State.CurrentLateralOffsetM, -MaxOffsetStep, MaxOffsetStep);
            State.CurrentLateralOffsetM += RelStepM;
            const double RelMarginM = ComputeCornerEdgeMarginM(V, HereAheadK, true);
            const double RelCapM = FMath::Max(FMath::Max(1.0, HereHalfWM - Car.HalfWidth - RelMarginM), FMath::Abs(HerePlanOffM));
            State.CurrentTrackLateralM = FMath::Clamp(HerePlanOffM + State.CurrentLateralOffsetM, -RelCapM, RelCapM);
            State.CurrentLateralOffsetM = State.CurrentTrackLateralM - HerePlanOffM;
            State.RefSlope = PlanSlopeHere;
            State.RefCurvInvM = 0.0;
            RefSlopeNow = PlanSlopeHere;
            RefCurvOffsetInvM = PlanCurvHere;
        }
    }

    State.LastAppliedFfWeight = 1.0;
    State.LastQuinticCurvFfInvM = RefCurvOffsetInvM;
    Out.AppliedOffsetM = State.CurrentLateralOffsetM;

    // -------------------------------------------------------------------------
    // 2. Unified 2-DOF Calibrated Frenet Preview Control Law (Zero Pure Pursuit, Zero Sagitta!)
    //    Consumes TourAIPhysicsCalibrator (L, K_us, tau_lat, C_f, C_r) directly:
    //      kappa_nom = kappa_ref - (omega_n^2 / v^2) * e_y + (2 * zeta * omega_n / v) * e_psi
    // -------------------------------------------------------------------------
    // Standing-start launch calm ramp & calibrated preview distance L_d.
    const double LaunchCalm = (State.TotalDistanceM < LaunchCalmEndDistanceM && V < 48.0)
        ? FMath::SmoothStep(LaunchCalmStartDistanceM, LaunchCalmEndDistanceM, State.TotalDistanceM)
        : 1.0;
    const double LookM = FMath::Clamp(
        V * Profile.LookaheadTimeS * (0.90 + 0.30 * (1.0 - In.Confidence)),
        FMath::Lerp(LaunchMinLookaheadM, Profile.MinLookaheadM, LaunchCalm),
        Profile.MaxLookaheadM);

    // Exact smooth line tangent & 2-DOF preview reference curvature kappa_ref(s)
    // (smooth multi-point preview out to 0.65 * LookM anticipates rapid S-bend reversals like Eau Rouge / Becketts).
    const FVector2D SmoothLineTangentHere = (Line.Length > 400.0)
        ? (Line.At(In.Here.Along + 200.0) - Line.At(In.Here.Along - 200.0)).GetSafeNormal()
        : In.Here.Tangent;
    const double RawHeadingErrRad = FMath::Atan2(
        FVector2D::CrossProduct(In.Forward, SmoothLineTangentHere),
        FMath::Max(1.e-4, In.Forward | SmoothLineTangentHere));
    const double PlanAngleRad = FMath::Atan(PlanSlopeHere);
    const double PsiTrackRad = RawHeadingErrRad - PlanAngleRad; // Heading error relative to track centerline

    const double KLineNow = bHasPlanSamples
        ? SampleSignedCurvatureAtAlongCm(Line, SignedCurvature, In.Here.Along)
        : KNow;
    const double KLinePrev = bHasPlanSamples
        ? (0.25 * KLineNow
            + 0.50 * SampleSignedCurvatureAtAlongCm(Line, SignedCurvature, In.Here.Along + 50.0 * FfPreviewM)
            + 0.25 * SampleSignedCurvatureAtAlongCm(Line, SignedCurvature, In.Here.Along + 100.0 * FfPreviewM))
        : KNow;
    double KRoadNow = KNow;
    double KRoadPrev = KNow;
    FVector2D CenterTangentHere = SmoothLineTangentHere;
    if (bHasPlanSamples)
    {
        if (bHasCenterLine)
        {
            CenterTangentHere = (In.CenterLine->Length > 400.0)
                ? (In.CenterLine->At(CenterHere.Along + 200.0) - In.CenterLine->At(CenterHere.Along - 200.0)).GetSafeNormal()
                : CenterHere.Tangent;
            KRoadNow = SampleCenterRoadCurvInterp(*In.CenterLine, CenterHere.Along);
            if (!bExactNominalC0)
            {
                const double KRoadMid = SampleCenterRoadCurvInterp(*In.CenterLine, CenterHere.Along + 50.0 * FfPreviewM);
                const double KRoadFar = SampleCenterRoadCurvInterp(*In.CenterLine, CenterHere.Along + 100.0 * FfPreviewM);
                KRoadPrev = 0.25 * KRoadNow + 0.50 * KRoadMid + 0.25 * KRoadFar;
            }
            else
            {
                KRoadPrev = KRoadNow;
            }
        }
        else
        {
            KRoadNow = SampleRoadCurvAtAlongCm(Line, SharedPlan, In.Here.Along, &CenterTangentHere);
            if (!bExactNominalC0)
            {
                const double KRoadMid = SampleRoadCurvAtAlongCm(Line, SharedPlan, In.Here.Along + 50.0 * FfPreviewM);
                const double KRoadFar = SampleRoadCurvAtAlongCm(Line, SharedPlan, In.Here.Along + 100.0 * FfPreviewM);
                KRoadPrev = 0.25 * KRoadNow + 0.50 * KRoadMid + 0.25 * KRoadFar;
            }
            else
            {
                KRoadPrev = KRoadNow;
            }
        }
    }

    const double ExactPsiTrackRad = bHasPlanSamples
        ? FMath::Atan2(FVector2D::CrossProduct(In.Forward, CenterTangentHere),
            FMath::Max(1.e-4, In.Forward | CenterTangentHere))
        : PsiTrackRad;

    double KRef = KLinePrev;
    double EyM = ActualOffFromLineM;
    double EPsiRad = RawHeadingErrRad;
    if (!bExactNominalC0)
    {
        KRef = (KRoadPrev + RefCurvOffsetInvM) / FMath::Max(0.50, 1.0 - KRoadPrev * State.CurrentTrackLateralM);
        EyM = CurCenterLatM - State.CurrentTrackLateralM;
        EPsiRad = ExactPsiTrackRad + FMath::Atan(RefSlopeNow);
    }

    Out.CrossTrackM = EyM;
    const double CornerDir = (FMath::Abs(KNow) > 0.004) ? (KNow > 0.0 ? 1.0 : -1.0) : 0.0;
    Out.OutwardErrM = (CornerDir != 0.0) ? FMath::Max(0.0, -EyM * CornerDir) : 0.0;

    // 2-DOF calibrated Frenet preview law (RFC Pillar 2):
    //   delta_nom = atan(L * K_ref) + K_us * v^2 * K_ref + K_y(v) * (-e_y) + K_psi(v) * e_psi + K_r * (r_ref - r)
    const double FrontRearBalanceShift = In.EffectiveThermal.bValid
        ? FMath::Clamp(In.EffectiveThermal.RearGripScale - In.EffectiveThermal.FrontGripScale, -0.10, 0.10) : 0.0;
    const double UndersteerFfRadPerMps2 = Car.UndersteerGradientRadPerMps2
        * (1.0 + C.ThermalBalanceUndersteerGain * FMath::Max(0.0, FrontRearBalanceShift));
    const double EffSteerPerCurvM = In.WheelbaseM + UndersteerFfRadPerMps2 * V * V;

    // Physical wet grip scaling sqrt(mu_eff / mu_dry) shared by 2-DOF bandwidth, yaw guard, and MF6.2 front-slip clamp.
    const double WetSlipEnvelopeScale = In.bWetActive
        ? FMath::Clamp(FMath::Sqrt(FMath::Clamp(In.LocalWetMuRatio * In.LocalHydroScale, 0.18, 1.0)),
            WetGripCal::WetSlipEnvelopeMinScale, 1.0)
        : 1.0;

    const double StressFade = FMath::Clamp((0.155 - In.Stress) / 0.060, 0.35, 1.0);
    // Pure-SI 2-DOF Butterworth-damped Frenet feedback (zeta = 0.75, omega_n = 1.33 * v / L_d) directly from TourAIPhysicsCalibrator:
    //   delta_nom = atan(L * K_ref) + K_us * v^2 * K_ref + K_y(v) * (-e_y) + K_psi(v) * e_psi + K_r * (r_ref - r)
    //   K_psi stays strictly at 2 * (L + K_us * v^2) / L_d (zero heading buzz), while K_y = (1 / zeta^2) * (L + K_us * v^2) / L_d^2
    //   gives optimal fastest-settling cross-track authority without overshoot across both front-heavy and rear-engined GT3s.
    const double InvLdPole = 1.0 / FMath::Max(4.0, LookM);
    constexpr double ButterworthInvZetaSq = 1.78; // 1 / zeta^2 for zeta = 0.75 Butterworth damping
    const double KyRadPerM = EffSteerPerCurvM * ButterworthInvZetaSq * (InvLdPole * InvLdPole);
    const double KpsiRadPerRad = EffSteerPerCurvM * (2.0 * InvLdPole);

    const double SteerFbEyRad = -SmoothSatSymmetric(KyRadPerM * EyM, 0.175, 0.78) * StressFade;
    const double SteerFbPsiRad = SmoothSatSymmetric(KpsiRadPerRad * EPsiRad, 0.150, 0.78) * StressFade;
    const double SteerFbTotalRad = SteerFbEyRad + SteerFbPsiRad;

    const double KNominal = KRef + SteerFbTotalRad / FMath::Max(1.5, EffSteerPerCurvM);
    Out.NominalCurvInvM = KNominal;

    // -------------------------------------------------------------------------
    // 3. Continuous C^1 Analytical Smooth-CBF-QP on Curvature kappa_cmd (~15 FLOPs)
    //    Replaces discrete bUseYawProj, bOnPlanSide, WetPlanSoftClamp, and aim-point pulls!
    // -------------------------------------------------------------------------
    double KCmd = KNominal;
    double CbfCurvDeltaInvM = 0.0;
    if (bHasPlanSamples)
    {
        // Exact centerline lateral velocity n_dot = v . r_center (zero phantom cross-velocity on diagonal racing lines!).
        const FVector2D CenterRightHere = RightNormal2D(CenterTangentHere);
        const double CenterLatVelMps = In.Velocity | CenterRightHere;

        const double CombinedWetLatScale = In.bWetActive
            ? FMath::Clamp(In.LocalWetMuRatio * In.LocalHydroScale, 0.18, 1.15) : 1.0;
        const double AeroPeakAyMps2 = In.Capability.bValid
            ? In.Capability.PeakLatAccelMps2
            : (Car.Grip * 9.81 * CombinedWetLatScale);
        const double PeakAyMps2 = FMath::Max(In.bWetActive ? 3.5 : 8.0, AeroPeakAyMps2);
        const double RLatEst = FMath::Clamp(FMath::Abs(In.FilteredLatAccelMps2) / PeakAyMps2, 0.0, 1.0);
        const double AvailLatRecMps2 = FMath::Max(
            In.bWetActive ? 4.5 : 6.0,
            PeakAyMps2 * FMath::Lerp(0.92, 0.72, RLatEst));

        const double HalfTrackM = In.Capability.bValid ? In.Capability.HalfTrackM : Car.HalfTrackM;
        const double TreadHalfM = In.Capability.bValid ? In.Capability.TireTreadHalfM : 0.16;
        const double FrontAxleM = In.Capability.bValid ? In.Capability.FrontAxleM : (Car.WheelbaseM * (1.0 - Car.StaticFrontShare));
        const double RearAxleM  = In.Capability.bValid ? In.Capability.RearAxleM  : (Car.WheelbaseM * Car.StaticFrontShare);

        // Continuous stop-distance half-width lookahead for each side separately (zero 0.15 m/s jump!).
        const double StopDsRightM = FMath::Clamp((V * FMath::Max(0.0, CenterLatVelMps)) / AvailLatRecMps2, 0.0, C.MaxStopWidthLookaheadM);
        const double StopDsLeftM  = FMath::Clamp((V * FMath::Max(0.0, -CenterLatVelMps)) / AvailLatRecMps2, 0.0, C.MaxStopWidthLookaheadM);
        const double StopHalfWR = (StopDsRightM > 0.25)
            ? FMath::Min(HereHalfWM, SampleHalfWidthInterpM(Line, In.CenterHalfWidthsM, In.Here.Along + StopDsRightM * 100.0))
            : HereHalfWM;
        const double StopHalfWL = (StopDsLeftM > 0.25)
            ? FMath::Min(HereHalfWM, SampleHalfWidthInterpM(Line, In.CenterHalfWidthsM, In.Here.Along + StopDsLeftM * 100.0))
            : HereHalfWM;
        Out.StopLookaheadHalfWidthM = FMath::Min(StopHalfWR, StopHalfWL);

        // Continuous side-specific margins (eliminates discontinuous bOnPlanSide switch completely!).
        const double OffLineMarginW = bCommandingOffLineCorridor ? 1.0 : 0.0;
        const double TargetMarginM = FMath::Lerp(FreeAirSteerGuardInwardMarginM, RacecraftSteerGuardInwardMarginM, OffLineMarginW);
        const double PlanClearRightM = FMath::Max(FreeAirSteerGuardInwardMarginM,
            (HereHalfWM - Car.HalfWidth) - FMath::Max(0.0, HerePlanOffM));
        const double PlanClearLeftM = FMath::Max(FreeAirSteerGuardInwardMarginM,
            (HereHalfWM - Car.HalfWidth) - FMath::Max(0.0, -HerePlanOffM));
        const double MarginRightM = FMath::Min(TargetMarginM, PlanClearRightM);
        const double MarginLeftM  = FMath::Min(TargetMarginM, PlanClearLeftM);

        // C^1 nominal-line envelope: strictly 0.0 inside clean C0 corridor (including straight-line drafting
        // on the exact nominal line, so curb-hugging exits like Ascari/Maggotts never trigger false mid-corner
        // CBF brake/throttle cuts), smoothly 1.0 whenever off-line, side-by-side, mistake-wide, or drifting past asphalt.
        const double PastAsphaltNowM = FMath::Abs(CurCenterLatM) - FMath::Max(0.5, HereHalfWM - Car.HalfWidth);
        const double OffNomSoloW = FMath::Max(
            SmoothStepRange(0.22, 0.55, FMath::Abs(ActualOffFromLineM)),
            SmoothStepRange(-0.08, 0.10, PastAsphaltNowM));
        const bool bOffLineOrSbsOrMistake = bCommandingOffLineCorridor
            || ActiveRacecraft.bSideBySide
            || (FMath::Abs(State.CurrentLateralOffsetM) > 0.25)
            || (FMath::Abs(MistakeWideM) > 1.e-4);
        const double CbfEnvelopeW = bOffLineOrSbsOrMistake ? 1.0 : OffNomSoloW;
        const double YawProjW = bOffLineOrSbsOrMistake ? 1.0 : OffNomSoloW;

        FSmoothCbfInput CbfIn;
        CbfIn.CenterLatM = CurCenterLatM;
        CbfIn.CenterLatVelMps = CenterLatVelMps;
        CbfIn.HeadingTrackYawRad = ExactPsiTrackRad;
        CbfIn.SpeedMps = V;
        CbfIn.NominalCurvInvM = KNominal;
        CbfIn.RoadCurvInvM = KRoadNow;
        CbfIn.TrackHalfWidthRightM = StopHalfWR;
        CbfIn.TrackHalfWidthLeftM = StopHalfWL;
        CbfIn.CarHalfWidthM = Car.HalfWidth;
        CbfIn.HalfTrackM = HalfTrackM;
        CbfIn.TireTreadHalfM = TreadHalfM;
        CbfIn.FrontAxleM = FrontAxleM;
        CbfIn.RearAxleM = RearAxleM;
        CbfIn.MarginRightM = MarginRightM;
        CbfIn.MarginLeftM = MarginLeftM;
        CbfIn.PeakLatAccelMps2 = PeakAyMps2;
        CbfIn.AvailRecoveryAccelMps2 = AvailLatRecMps2;
        CbfIn.RearSlipRad = In.RearSlip;
        CbfIn.CbfEnvelopeWeight = CbfEnvelopeW;
        CbfIn.YawProjWeight = YawProjW;
        CbfIn.SteerMaxCurvInvM = FMath::Tan(FMath::DegreesToRadians(FMath::Clamp(In.SteerLimitDeg, 5.0, 45.0))) / FMath::Max(1.0, In.WheelbaseM);

        const FSmoothCbfOutput CbfOut = SolveSmoothCbfQp(CbfIn);
        KCmd = CbfOut.SafeCurvInvM;
        CbfCurvDeltaInvM = CbfOut.CurvDeltaInvM;
        Out.SafeCurvInvM = CbfOut.SafeCurvInvM;
        Out.CbfCurvDeltaInvM = CbfOut.CurvDeltaInvM;
        Out.TrackBarrierH = CbfOut.MinBarrierM;
        Out.YawProjectedHalfWidthM = CbfOut.YawProjectedHalfWidthM;
        Out.CbfThrottleScale = CbfOut.ThrottleScale;
        Out.CbfBrakeFloor = CbfOut.BrakeFloor;
    }
    else
    {
        Out.SafeCurvInvM = KCmd;
    }

    // -------------------------------------------------------------------------
    // 4. 2-DOF Physical Steering Law + Yaw Guard + Smooth MF6.2 Front-Slip Saturation
    // -------------------------------------------------------------------------
    const double RefSteerRad = FMath::Atan(In.WheelbaseM * KRef)
        + FMath::Clamp(UndersteerFfRadPerMps2 * V * V * KRef, -C.UndersteerFfClampRad, C.UndersteerFfClampRad);
    // Apply Smooth-CBF-QP curvature correction directly via full 2-DOF steering sensitivity
    // (L + K_us * v^2) so UndersteerFfClampRad NEVER clips safety barrier recovery authority!
    const double CbfSteerDeltaRad = SmoothSatSymmetric(EffSteerPerCurvM * CbfCurvDeltaInvM, 0.28, 0.80);
    const double BaseSteerRad = RefSteerRad + SteerFbTotalRad + CbfSteerDeltaRad;

    const double DesiredYaw = V * (KRef + CbfCurvDeltaInvM);
    const double YawError = DesiredYaw - In.YawRate;

    // Universal post-peak yaw guard using shared wet slip-angle scaling sqrt(mu_eff / mu_dry).
    const double AbsRearSlipRad = FMath::Abs(In.RearSlip);
    const double YawOvershootInSpinDir = (YawError * In.RearSlip > 0.0) ? FMath::Abs(YawError) : 0.0;
    const double HighSpeedSlipBlend = SmoothStepRange(C.YawGuardHighSpeedBlendLoMps, C.YawGuardHighSpeedBlendHiMps, V);
    const double EffSlipOnsetRad = FMath::Lerp(C.YawGuardLowSpeedSlipOnsetRad, C.YawGuardSlipOnsetRad, HighSpeedSlipBlend) * WetSlipEnvelopeScale;
    const double EffSlipFullRad  = FMath::Lerp(C.YawGuardLowSpeedSlipFullRad, C.YawGuardSlipFullRad, HighSpeedSlipBlend) * WetSlipEnvelopeScale;
    const double SevereSlipW = SmoothStepRange(C.YawGuardSevereSlipOnsetRad * WetSlipEnvelopeScale,
        C.YawGuardSevereSlipFullRad * WetSlipEnvelopeScale, AbsRearSlipRad);
    const double YawOrSevereW = FMath::Max(
        SmoothStepRange(EffSlipOnsetRad, EffSlipFullRad, AbsRearSlipRad)
            * SmoothStepRange(C.YawGuardMinOvershootRadS, C.YawGuardFullOvershootRadS, YawOvershootInSpinDir),
        SevereSlipW);
    const double UniversalYawGuardW = SmoothStepRange(C.YawGuardSpeedOnsetMps, C.YawGuardSpeedFullMps, V) * YawOrSevereW;
    State.LastHighSpeedYawGuardW = UniversalYawGuardW;
    Out.HighSpeedYawGuardW = UniversalYawGuardW;

    const double DiffYawGuardScale = FMath::Clamp(Profile.CountersteerGain, 0.45, 1.0);
    const double EffYawDampGain = Profile.YawDampGain + C.YawGuardExtraDampGainS * UniversalYawGuardW * DiffYawGuardScale;
    const double EffRearDeadbandRad = Profile.RearSlipDeadbandRad * WetSlipEnvelopeScale;
    const double ExcessRearSlip = In.RearSlip - FMath::Clamp(In.RearSlip, -EffRearDeadbandRad, EffRearDeadbandRad);
    const double CountersteerRad = Profile.CountersteerGain * ExcessRearSlip;
    Out.CountersteerRad = CountersteerRad;

    // Braking split-mu countersteer feedforward when |mu_L - mu_R| > SplitMuOnsetDelta.
    double SplitMuCountersteerRad = 0.0;
    if (In.bWetActive && In.PrevBrakePedal > 0.15 && FMath::Abs(In.SplitMuDelta) > WetGripCal::SplitMuOnsetDelta)
    {
        const double ExcessSplit = FMath::Abs(In.SplitMuDelta) - WetGripCal::SplitMuOnsetDelta;
        const double BrakeW = SmoothStepRange(0.15, 0.75, In.PrevBrakePedal);
        const double SpeedW = SmoothStepRange(12.0, 35.0, V);
        SplitMuCountersteerRad = FMath::Clamp(
            FMath::Sign(In.SplitMuDelta) * WetGripCal::SplitMuCountersteerGainRad * ExcessSplit * BrakeW * SpeedW,
            -WetGripCal::SplitMuMaxSteerRad, WetGripCal::SplitMuMaxSteerRad);
    }
    Out.SplitMuCountersteerRad = SplitMuCountersteerRad;

    double CommandAngleRad = BaseSteerRad + EffYawDampGain * YawError + CountersteerRad + SplitMuCountersteerRad;

    // Smooth MF6.2 peak front slip-angle saturation (alpha_f,peak * sqrt(mu_eff/mu_dry)),
    // bypassed cleanly when actively countersteering an oversteer slide.
    double FrontUndersteerExcessRad = 0.0;
    const bool bCountersteeringCmd = (CommandAngleRad * In.RearSlip) > 0.0;
    const bool bBypassFrontWashout = ActiveRacecraft.bActive
        ? (bCountersteeringCmd && (FMath::Abs(ExcessRearSlip) >= 0.03 || UniversalYawGuardW >= 0.05))
        : (FMath::Abs(ExcessRearSlip) >= 0.03 || UniversalYawGuardW >= 0.05);
    const double EffPeakFrontSlipRad = Profile.PeakFrontSlipRad * WetSlipEnvelopeScale;
    if (V > 12.0 && Profile.FrontWashoutLimitGain > 0.0 && !bBypassFrontWashout)
    {
        const double FrontSlipCmd = CommandAngleRad - In.FrontVelAngle;
        const double SatSlip = SmoothSatSymmetric(FrontSlipCmd, EffPeakFrontSlipRad, 0.85);
        const double ClampedFront = In.FrontVelAngle + SatSlip;
        FrontUndersteerExcessRad = FMath::Max(0.0, FMath::Abs(FrontSlipCmd) - EffPeakFrontSlipRad);
        CommandAngleRad = FMath::Lerp(CommandAngleRad, ClampedFront, Profile.FrontWashoutLimitGain);
    }
    Out.FrontUndersteerExcessRad = FrontUndersteerExcessRad;

    if (!In.bReleaseGravelSteerClamp && In.ActiveGravelFraction > TourDrive::AiSurfaceActiveThreshold)
    {
        const double GravelClampedSteer = FMath::Clamp(CommandAngleRad, -TourDrive::AiGravelSteerCapRad, TourDrive::AiGravelSteerCapRad);
        CommandAngleRad = FMath::Lerp(CommandAngleRad, GravelClampedSteer, In.ActiveGravelFraction);
    }

    const bool bRearFlashHot = In.EffectiveThermal.bValid && (In.EffectiveThermal.RearMaxFlashC > C.HotRearFlashOnsetC);
    const double ExcessThermalRearSlipRad = FMath::Max(0.0, AbsRearSlipRad - C.HotRearSlipOnsetRad);
    double RearFlashSteerRateScale = 1.0;
    if (bRearFlashHot && ExcessThermalRearSlipRad > 0.0)
    {
        const double RearFlashHotBlend = SmoothStepRange(C.HotRearFlashOnsetC, C.HotRearSteerDampFullC, In.EffectiveThermal.RearMaxFlashC);
        const double RawSteerDamp = FMath::Clamp(1.0 - C.HotRearSteerDampPerRad * ExcessThermalRearSlipRad, C.HotRearSteerMinScale, 1.0);
        RearFlashSteerRateScale = FMath::Lerp(1.0, RawSteerDamp, RearFlashHotBlend);
    }

    if (!In.bHasDriven)
    {
        State.FilteredSteerRad = CommandAngleRad;
    }
    else
    {
        const double BaseSteerRateRadPerS = FMath::Clamp(C.SteerRateBwScale * Profile.SteerBandwidthHz, C.SteerRateMinRadS, C.SteerRateMaxRadS);
        const double BandwidthNext = FMath::FInterpTo(State.FilteredSteerRad, CommandAngleRad, SafeDt, Profile.SteerBandwidthHz);
        const double DesiredSteerDelta = BandwidthNext - State.FilteredSteerRad;
        const bool bCatchingOversteer = (FMath::Abs(CountersteerRad) > 0.02) && ((DesiredSteerDelta * CountersteerRad) > 0.0);
        const double CatchUnbindW = FMath::Max(UniversalYawGuardW,
            SmoothStepRange(C.HotRearCatchUnbindSlipLoRad, C.HotRearCatchUnbindSlipHiRad, AbsRearSlipRad));
        const double CountersteerBoost = bCatchingOversteer
            ? (bRearFlashHot
                ? FMath::Lerp(1.25, FMath::Lerp(1.60, C.YawGuardCountersteerBoost, UniversalYawGuardW), CatchUnbindW)
                : FMath::Lerp(1.60, C.YawGuardCountersteerBoost, UniversalYawGuardW))
            : 1.0;
        const double EffectiveSteerDamp = bCatchingOversteer
            ? FMath::Lerp(RearFlashSteerRateScale, 1.0, CatchUnbindW)
            : RearFlashSteerRateScale;
        const double MaxStep = BaseSteerRateRadPerS * CountersteerBoost * EffectiveSteerDamp * SafeDt;
        State.FilteredSteerRad += FMath::Clamp(DesiredSteerDelta, -MaxStep, MaxStep);
    }

    Out.Steering = float(FMath::Clamp(FMath::RadiansToDegrees(State.FilteredSteerRad) / FMath::Max(0.1, In.SteerLimitDeg), -1.0, 1.0));
    return Out;
}
}
