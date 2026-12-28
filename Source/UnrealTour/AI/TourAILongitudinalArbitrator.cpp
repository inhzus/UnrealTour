#include "TourAILongitudinalArbitrator.h"
#include "TourAILateralSafety.h"
#include "TourAISpatialField.h"
#include "TourAITrajectorySolver.h"
#include "../TourRacingDriver.h"

namespace TourAI
{
double FTourAILongitudinalArbitrator::ComputeYellowFlagStopDistM(double SpeedMps, double EffectiveBrakeDecelMps2)
{
    using namespace LongitudinalCal;
    const double V = FMath::Max(0.0, SpeedMps);
    const double SafeDecel = FMath::Max(5.0, EffectiveBrakeDecelMps2);
    return (V * V) / (2.0 * SafeDecel) + YellowFlagReactionTimeS * V + YellowFlagStopPadM;
}

double FTourAILongitudinalArbitrator::ComputeYellowFlagSpeedCapMps(
    double BumperGapM, double EgoSpeedMps, double ObstacleSpeedMps, double EffectiveBrakeDecelMps2)
{
    using namespace LongitudinalCal;
    const double SafeDecel = FMath::Max(5.0, EffectiveBrakeDecelMps2);
    const double ObsV = FMath::Max(0.0, ObstacleSpeedMps);
    const double AvailStopM = FMath::Max(0.0, BumperGapM - YellowFlagStopPadM - YellowFlagReactionTimeS * FMath::Max(0.0, EgoSpeedMps));
    return FMath::Sqrt(ObsV * ObsV + 2.0 * SafeDecel * AvailStopM);
}

FLongitudinalArbitratorOutput FTourAILongitudinalArbitrator::Evaluate(
    const FLongitudinalArbitratorInput& In,
    FLongitudinalArbitratorState& State)
{
    using namespace LongitudinalCal;
    using namespace TourDrive::LateralControlCalibration;

    FLongitudinalArbitratorOutput Out;
    if (!In.Line || !In.SharedPlan || !In.Speed || !In.Curvature || !In.Car || !In.Profile || !In.ActiveRacecraft)
    {
        return Out;
    }

    const TourDrive::FRoute& Line = *In.Line;
    const TourBrakePlanner::FRouteBrakePlan& SharedPlan = *In.SharedPlan;
    const TArray<double>& Speed = *In.Speed;
    const TArray<double>& Curvature = *In.Curvature;
    const TourDrive::FVehicleEnvelope& Car = *In.Car;
    const TourDrive::FAIDifficultyProfile& Profile = *In.Profile;
    const TourDrive::FRacecraftInput& ActiveRacecraft = *In.ActiveRacecraft;
    const double SafeDt = In.SafeDt;
    const double V = In.SpeedMps;
    const int32 N = Speed.Num();
    const bool bHasPlanSamples = (SharedPlan.Samples.Num() == N);

    // 1. Sample nominal reference speed & planned acceleration along out-in-out profile.
    const int32 I = In.Here.Edge;
    const int32 J = (I + 1) % N;
    const double DsCm = Line.Stations[I + 1] - Line.Stations[I];
    const double Fraction = (J == 0 && In.Here.Along == 0.0) ? 1.0 : (In.Here.Along - Line.Stations[I]) / DsCm;
    double VPlan = FMath::Lerp(Speed[I], Speed[J], Fraction);
    const double AccelLocal = 50.0 * (FMath::Square(Speed[J]) - FMath::Square(Speed[I])) / FMath::Max(1.0, DsCm);
    const double LocalCurv = FMath::Lerp(Curvature[I], Curvature[J], Fraction);
    Out.LocalCurvInvM = LocalCurv;

    const double LiveDraft = ActiveRacecraft.bActive ? FMath::Clamp(ActiveRacecraft.AeroDraft, 0.0, 1.0) : 0.0;
    const double NetDfLoss = In.Capability.bValid ? In.Capability.DraftNetDownforceLoss : Gt3DraftNetDownforceLoss;
    const double DirtyAirDownforceScale = 1.0 - NetDfLoss * LiveDraft;

    const bool bHasActiveMistake = (FMath::Abs(ActiveRacecraft.MistakeApexWideOffsetM) > 1.e-4)
        || (ActiveRacecraft.MistakeBrakeDelayM > 1.e-4)
        || (ActiveRacecraft.MistakeExitThrottleScale < 0.99);
    const bool bAttackPushActive = ActiveRacecraft.bActive && ActiveRacecraft.bCommittedAttack
        && !bHasActiveMistake
        && (In.CbfThrottleScale >= 0.99)
        && (!In.EffectiveThermal.bValid || FMath::Max(In.EffectiveThermal.FrontMaxFlashC, In.EffectiveThermal.RearMaxFlashC) < 130.0);

    const double VPlanNominal = VPlan;
    // Committed late-braking onset shift (strictly on straight approach, fades to 0 by turn-in
    // AND fades smoothly when already carrying slipstream overspeed V > VPlan so kinetic energy is respected!).
    if (bAttackPushActive && AccelLocal < -1.2 && LocalCurv < 0.0045)
    {
        const double OverspeedFade = 1.0 - SmoothStepRange(0.5, 2.5, V - VPlanNominal);
        const double LateBrakeW = (1.0 - SmoothStepRange(0.0020, 0.0045, LocalCurv))
            * SmoothStepRange(1.2, 4.5, -AccelLocal) * OverspeedFade;
        const double LateShiftM = 5.5 * LateBrakeW;
        if (LateShiftM > 0.25)
        {
            const double BackAlongCm = FMath::Fmod(FMath::Fmod(In.Here.Along - LateShiftM * 100.0, Line.Length) + Line.Length, Line.Length);
            const int32 BackEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, BackAlongCm) - 1, 0, N - 1);
            const int32 BackNext = (BackEdge + 1) % N;
            const double BackFrac = (BackAlongCm - Line.Stations[BackEdge]) / FMath::Max(1.0, Line.Stations[BackEdge + 1] - Line.Stations[BackEdge]);
            const double VBack = FMath::Lerp(Speed[BackEdge], Speed[BackNext], BackFrac);
            if (VBack > VPlan)
            {
                VPlan = FMath::Min(VBack, VPlan * 1.048);
            }
        }
    }

    const double AttackAnticipationScale = bAttackPushActive ? 0.90 : 1.0;
    const double MistakeBrakeTrimM = FMath::Clamp(ActiveRacecraft.MistakeBrakeDelayM, 0.0, 4.2) * PressureMistakeBrakeDelayScale;
    const double AnticipationM = FMath::Clamp(V * Profile.BrakeAnticipationS * AttackAnticipationScale - MistakeBrakeTrimM, 1.2, 10.0);
    const double AheadAlongCm = FMath::Fmod(In.Here.Along + AnticipationM * 100.0, Line.Length);
    const int32 AheadEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, AheadAlongCm) - 1, 0, N - 1);
    const int32 AheadNext = (AheadEdge + 1) % N;
    const double AheadFrac = (AheadAlongCm - Line.Stations[AheadEdge]) / FMath::Max(1.0, Line.Stations[AheadEdge + 1] - Line.Stations[AheadEdge]);
    const double VAhead = FMath::Lerp(Speed[AheadEdge], Speed[AheadNext], AheadFrac);
    // Use unshifted VPlanNominal for finite-difference AccelAhead so the +4.8% late-brake VPlan boost
    // never injects a phantom -90 m/s^2 acceleration spike when AnticipationM shrinks to 1.2 m at low speed!
    const double AccelAhead = (VAhead * VAhead - VPlanNominal * VPlanNominal) / (2.0 * AnticipationM);
    double AccelPlan = FMath::Clamp((VAhead < VPlanNominal) ? FMath::Min(AccelLocal, AccelAhead) : AccelLocal, -25.0, 20.0);

    const double VPlanRaw = VPlan;
    if ((LiveDraft > 0.05 || bAttackPushActive) && AccelPlan >= -0.25 && LocalCurv < 0.0025 && VAhead >= VPlan - 0.35)
    {
        const double Check55Cm = FMath::Fmod(In.Here.Along + 5500.0, Line.Length);
        const double Check115Cm = FMath::Fmod(In.Here.Along + 11500.0, Line.Length);
        const int32 Check55Edge = FMath::Clamp(Algo::UpperBound(Line.Stations, Check55Cm) - 1, 0, N - 1);
        const int32 Check115Edge = FMath::Clamp(Algo::UpperBound(Line.Stations, Check115Cm) - 1, 0, N - 1);
        if (Speed[Check55Edge] >= VPlan - 0.75 && Speed[Check115Edge] >= VPlan - 1.25)
        {
            const double TowBoostMps = FMath::Max(LiveDraft * 3.6, bAttackPushActive ? 2.4 : 0.0);
            const double MaxPhysV = (Car.RedlineMps > 10.0) ? (Car.RedlineMps - 0.5) : (VPlan + TowBoostMps);
            VPlan = FMath::Min(VPlan + TowBoostMps, MaxPhysV);
        }
    }

    const double StationM = In.Here.Along * 0.01;
    // P1-05: Replaced legacy 730 m cosine pace jitter with deterministic per-car + per-corner-ID
    // human skill variance (strictly neutral on High difficulty and on straights!).
    const double HereHalfWForVarM = (In.CenterHalfWidthsM && In.CenterHalfWidthsM->IsValidIndex(I))
        ? (*In.CenterHalfWidthsM)[I] : (Line.HalfWidth * 0.01);
    const double HerePlanLatForVarM = bHasPlanSamples ? SharedPlan.Samples[I].LateralOffsetM : 0.0;
    const FHumanCornerSkillVariance HumanVar = FTourAILateralSafety::ComputeHumanCornerSkillVariance(
        In.CarIndex,
        uint8(Profile.Tier),
        StationM,
        Line.Length * 0.01,
        In.CircuitTopology,
        LocalCurv,
        HerePlanLatForVarM,
        HereHalfWForVarM,
        Car.HalfWidth,
        ActiveRacecraft.bSideBySide);
    if (HumanVar.EarlyBrakeShiftM > 0.25 && Line.Length > 100.0)
    {
        const double EarlyCm = FMath::Fmod(In.Here.Along + HumanVar.EarlyBrakeShiftM * 100.0, Line.Length);
        const int32 EarlyEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, EarlyCm) - 1, 0, N - 1);
        const int32 EarlyNext = (EarlyEdge + 1) % N;
        const double EarlyFrac = (EarlyCm - Line.Stations[EarlyEdge]) / FMath::Max(1.0, Line.Stations[EarlyEdge + 1] - Line.Stations[EarlyEdge]);
        const double VEarly = FMath::Lerp(Speed[EarlyEdge], Speed[EarlyNext], EarlyFrac);
        if (VEarly < VPlan)
        {
            VPlan = VEarly;
        }
    }

    // P1-07: Physical standing-water hydroplaning grip scale eta_hydro(v) matching UltraDrive.cpp:411
    // (strictly 1.0 when dry / Car.Wetness <= 0.35).
    const double HydroGripScale = HydroplaningCal::ComputeGripScale(V, Car.Wetness);
    const double HydroCornerScale = (HydroGripScale < 0.999 && LocalCurv > 0.0020)
        ? FMath::Lerp(1.0, FMath::Sqrt(HydroGripScale), SmoothStepRange(0.0020, 0.0065, LocalCurv))
        : 1.0;

    // P1-02 / P1-03: Gentle -8% courtesy speed lift when actively yielding under BlueFlagYield.
    const double BlueFlagScale = (ActiveRacecraft.DriverMode == EAIDriverMode::BlueFlagYield)
        ? FMath::Clamp(ActiveRacecraft.BlueFlagSpeedScale, 0.80, 1.0) : 1.0;

    // =========================================================================
    // CONSTRAINT 1: v_grip_ellipse — Single Friction-Circle Corner Speed Bound
    // (Single dirty-air deduction via FAIVehicleCapabilityView; no Layer 4 duplicate,
    //  no Layer 5 duplicate EdgeOvershoot/Washout, no anonymous GentleOffsetTrim!)
    // =========================================================================
    const double RecoveryErrM = (FMath::Abs(In.AppliedOffsetM) > 0.25) ? 0.0 : FMath::Abs(In.CrossTrackM);
    const double SevereWashoutM = (Profile.Tier != TourDrive::EAIDifficulty::High && FMath::Abs(In.CurrentLateralOffsetM) < 0.25)
        ? FMath::Max(FMath::Max(0.0, FMath::Abs(In.CrossTrackM) - 2.40), FMath::Max(0.0, In.OutwardErrM - 1.15))
        : ((FMath::Abs(In.CurrentLateralOffsetM) < 0.25) ? FMath::Max(0.0, FMath::Abs(In.CrossTrackM) - 3.50) : 0.0);
    const double Recovery = FMath::Clamp((RecoveryErrM - Profile.RecoveryStartM) * 0.075, 0.0, 0.12)
        + FMath::Clamp(SevereWashoutM * 0.16, 0.0, 0.30);
    const double WashoutBrakeFloor = FMath::Clamp(SevereWashoutM * 0.48, 0.0, 0.78);
    const double RawUndersteerTrim = (In.FrontUndersteerExcessRad > 0.022 && In.OutwardErrM > 1.45)
        ? FMath::Clamp((In.FrontUndersteerExcessRad - 0.022) * 0.9 + (In.OutwardErrM - 1.45) * 0.045, 0.0, 0.06)
        : 0.0;
    State.SmoothedUndersteerTrim = FMath::FInterpTo(State.SmoothedUndersteerTrim, RawUndersteerTrim, SafeDt,
        RawUndersteerTrim > State.SmoothedUndersteerTrim ? 4.0 : 3.5);
    const double MaxCombinedTrim = (SevereWashoutM > 0.0) ? 0.35 : 0.20;
    const double CombinedTrim = FMath::Min(MaxCombinedTrim, (1.0 - In.Confidence) + Recovery + State.SmoothedUndersteerTrim);

    // Single dirty-air cornering downforce deduction (uses real vehicle capability loss, 1.0 in clean air).
    const double LocalVertK = bHasPlanSamples
        ? FMath::Lerp(SharedPlan.Samples[I].VerticalCurvInvM, SharedPlan.Samples[J].VerticalCurvInvM, Fraction) : 0.0;
    const double SingleDirtyAirCornerScale = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(
        LiveDraft, V, LocalCurv, LocalVertK);
    const double DebrisScale = (In.ActiveMaxTireDebris > TourDrive::AiSurfaceActiveThreshold && LocalCurv > 0.0020)
        ? (1.0 - TourDrive::AiDirtyTireCornerSpeedMargin * In.ActiveMaxTireDebris) : 1.0;
    const double CbfSpeedScale = (In.CbfThrottleScale < 0.99) ? FMath::Lerp(0.76, 1.0, In.CbfThrottleScale) : 1.0;

    const double VGripEllipse = VPlan * (1.0 - CombinedTrim) * SingleDirtyAirCornerScale * DebrisScale * CbfSpeedScale * HydroCornerScale * BlueFlagScale;
    Out.VGripEllipseMps = VGripEllipse;

    // =========================================================================
    // CONSTRAINT 2: v_brake_kinematic — Unified Forward Braking + Displaced-Arc Envelope
    // (Merges legacy SlipstreamBrakeCal 8-point LUT + SolveDisplacedArcBraking into ONE!)
    // =========================================================================
    double VBrakeKinematic = VPlan;
    const double DirtyAirLoss = 1.0 - DirtyAirDownforceScale;
    const bool bCommittedOutOfWake = bAttackPushActive && (LiveDraft < CommittedWakeExemptDraft);
    const bool bSlipstreamOverspeedNow = (LiveDraft > 0.05 || DirtyAirLoss > 0.02) && (V > VPlanRaw + 0.8);
    const bool bDirtyAirCornerLookNow = (LiveDraft > 0.10) && (V > TourDrive::DirtyAirCornerBudgetCal::SpeedOnsetMps) && (V >= VPlanRaw - 0.50);
    const bool bCurvedHighAeroApproach = (V >= 46.0) && (LiveDraft >= 0.15) && (LocalCurv < 0.0075);
    const bool bApproachCurvOk = (LocalCurv < 0.0035) || bCurvedHighAeroApproach;

    if (ActiveRacecraft.bActive && !bCommittedOutOfWake && bApproachCurvOk && (bSlipstreamOverspeedNow || bDirtyAirCornerLookNow))
    {
        const double HydroNowScale = HydroplaningCal::ComputeGripScale(V, Car.Wetness);
        const double EffBrkDecelNow = FMath::Max(5.0,
            (Car.BrakeCapacityN(FMath::Max(15.0, V)) / FMath::Max(100.0, Car.Mass))
            * Profile.BrakeUse * BrakeMarginScale * DirtyAirDownforceScale * HydroNowScale);
        const double AdaptiveLookHorizonM = ComputeAdaptiveBrakeLookaheadM(V, EffBrkDecelNow);
        constexpr int32 AdaptiveLookSteps = MaxDisplacedArcSamples - 1;
        const double AdaptiveLookStepM = AdaptiveLookHorizonM / double(AdaptiveLookSteps);

        for (int32 StepIdx = 1; StepIdx <= AdaptiveLookSteps; ++StepIdx)
        {
            const double LookD = double(StepIdx) * AdaptiveLookStepM;
            const double FutAlongCm = FMath::Fmod(In.Here.Along + LookD * 100.0, Line.Length);
            const int32 FutEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, FutAlongCm) - 1, 0, N - 1);
            const int32 FutNext = (FutEdge + 1) % N;
            const double FutFrac = (FutAlongCm - Line.Stations[FutEdge]) / FMath::Max(1.0, Line.Stations[FutEdge + 1] - Line.Stations[FutEdge]);
            const double VFut = FMath::Lerp(Speed[FutEdge], Speed[FutNext], FutFrac);
            const double KFut = FMath::Lerp(Curvature[FutEdge], Curvature[FutNext], FutFrac);
            const double VertKFut = bHasPlanSamples
                ? FMath::Lerp(SharedPlan.Samples[FutEdge].VerticalCurvInvM, SharedPlan.Samples[FutNext].VerticalCurvInvM, FutFrac) : 0.0;
            const bool bHighAeroCornerFut = (KFut >= 0.0040) && (VFut >= 42.0);
            const bool bCurvedBrakeZoneFut = bCurvedHighAeroApproach && (VFut < V - 2.0);
            if (!bSlipstreamOverspeedNow && !bHighAeroCornerFut && !bCurvedBrakeZoneFut) continue;

            const double DirtyFutScale = (LiveDraft > 0.10)
                ? TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(LiveDraft, VFut, KFut, VertKFut) : 1.0;
            if (!bSlipstreamOverspeedNow && !bCurvedBrakeZoneFut && DirtyFutScale >= 0.998) continue;

            const double VTgtFut = VFut * DirtyFutScale;
            if (VTgtFut >= VPlan && VTgtFut >= V) continue;

            const double VMidMps = FMath::Max(15.0, FMath::Sqrt(0.5 * (V * V + VTgtFut * VTgtFut)));
            const double HydroBrkScale = HydroplaningCal::ComputeGripScale(VMidMps, Car.Wetness);
            const double SafeBrkDecel = FMath::Max(5.0,
                (Car.BrakeCapacityN(VMidMps) / FMath::Max(100.0, Car.Mass))
                * Profile.BrakeUse * BrakeMarginScale * DirtyAirDownforceScale * HydroBrkScale);
            const double VSafeHere = FMath::Sqrt(VTgtFut * VTgtFut + 2.0 * SafeBrkDecel * LookD);
            if (VSafeHere < VBrakeKinematic)
            {
                VBrakeKinematic = VSafeHere;
                if (VSafeHere < V)
                {
                    const double ReqAcc = (VTgtFut * VTgtFut - V * V) / (2.0 * LookD);
                    if (ReqAcc < AccelPlan) AccelPlan = ReqAcc;
                }
            }
        }
    }

    // Displaced-arc off-line braking envelope (pure geometric curvature + coupled friction ellipse).
    double RawOffLineSpeedCap = 0.0;
    double OffLineSpeedCap = 0.0;
    bool bOffLineBrakeComp = false;
    const bool bAllowOffLineComp = In.bCommandingOffLineCorridor || (FMath::Abs(In.CurrentLateralOffsetM) > 0.25);
    if (bAllowOffLineComp && bHasPlanSamples)
    {
        FTourAITrajectorySolver::FOffLineSolveInput SolveIn;
        SolveIn.Line = &Line;
        SolveIn.SharedPlan = &SharedPlan;
        SolveIn.CenterHalfWidthsM = (In.CenterHalfWidthsM && !In.CenterHalfWidthsM->IsEmpty()) ? In.CenterHalfWidthsM->GetData() : nullptr;
        SolveIn.NumHalfWidths = In.CenterHalfWidthsM ? In.CenterHalfWidthsM->Num() : 0;
        SolveIn.BrakeEnv = Car.BuildBrakeEnvelope();
        const double AttackLatCap = (Profile.Tier == TourDrive::EAIDifficulty::High) ? 0.935 : 0.900;
        const double AttackBrkCap = (Profile.Tier == TourDrive::EAIDifficulty::High) ? 0.968 : 0.955;
        SolveIn.LateralUse = bAttackPushActive ? FMath::Min(AttackLatCap, Profile.LateralUse * 1.008) : Profile.LateralUse;
        SolveIn.BrakeUse = bAttackPushActive ? FMath::Min(AttackBrkCap, Profile.BrakeUse * 1.032) : Profile.BrakeUse;
        SolveIn.DownforceUse = Profile.DownforceUse;
        SolveIn.TrailBrakeExponent = Profile.TrailBrakeExponent;
        SolveIn.VehicleHalfWidthM = Car.HalfWidth;
        SolveIn.HereAlongM = In.Here.Along * 0.01;
        SolveIn.CurrentSpeedMps = V;
        const FVector2D LineRight(-In.Here.Tangent.Y, In.Here.Tangent.X);
        SolveIn.CurrentLatVelMps = In.Velocity | LineRight;
        SolveIn.CurrentOffsetM = In.CurrentLateralOffsetM;
        SolveIn.TargetOffsetM = In.TargetLateralOffsetM;
        SolveIn.TargetTrackLateralM = In.bCommandingOffLineCorridor ? In.CurrentTrackLateralM : 0.0;
        SolveIn.bUseTrackCenterlineLat = In.bCommandingOffLineCorridor;
        SolveIn.bSideBySide = ActiveRacecraft.bSideBySide;
        SolveIn.bActiveInsideDefense = ActiveRacecraft.bActive && ActiveRacecraft.bActiveInsideDefense;
        SolveIn.BlendRateMps = In.LateralOffsetBlendRateMps;
        // Single dirty-air ownership: displaced-arc uses full neutral 1.0 downforce since
        // SingleDirtyAirCornerScale + forward braking lookahead already budget dirty air once!
        SolveIn.DirtyAirDownforceScale = 1.0;
        SolveIn.Thermal = In.EffectiveThermal;

        const FDisplacedArcResult ArcRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(SolveIn);
        if (ArcRes.bActive && ArcRes.SpeedCapMps > 0.0)
        {
            RawOffLineSpeedCap = ArcRes.SpeedCapMps;
        }
    }

    const double OffLineRiseRateMps2 = (ActiveRacecraft.bActive && ActiveRacecraft.bSideBySide && ActiveRacecraft.bTwoWideExitRelease)
        ? OffLineRiseTwoWideExitMps2 : OffLineRiseNominalMps2;
    if (RawOffLineSpeedCap > 0.0 && RawOffLineSpeedCap < VPlan)
    {
        if (State.SmoothedOffLineCapMps <= 0.0)
            State.SmoothedOffLineCapMps = FMath::Max(V, VPlan);
        State.SmoothedOffLineCapMps += FMath::Clamp(
            RawOffLineSpeedCap - State.SmoothedOffLineCapMps, -OffLineDropSlewMps2 * SafeDt, OffLineRiseRateMps2 * SafeDt);
        OffLineSpeedCap = State.SmoothedOffLineCapMps;
    }
    else if (State.SmoothedOffLineCapMps > 0.0)
    {
        State.SmoothedOffLineCapMps += OffLineRiseRateMps2 * SafeDt;
        if (State.SmoothedOffLineCapMps >= VPlan - 0.05) State.SmoothedOffLineCapMps = 0.0;
        else OffLineSpeedCap = State.SmoothedOffLineCapMps;
    }

    if (OffLineSpeedCap > 0.0 && OffLineSpeedCap < VPlan)
    {
        const double EffectiveOffCap = (bAttackPushActive && LocalCurv < 0.0045)
            ? FMath::Lerp(FMath::Min(VPlan, OffLineSpeedCap * 1.045), OffLineSpeedCap, SmoothStepRange(0.0020, 0.0045, LocalCurv))
            : OffLineSpeedCap;
        if (EffectiveOffCap < VBrakeKinematic)
        {
            VBrakeKinematic = EffectiveOffCap;
            bOffLineBrakeComp = true;
        }
    }
    Out.VBrakeKinematicMps = VBrakeKinematic;
    Out.OffLineSpeedCapMps = OffLineSpeedCap;
    Out.bOffLineBrakeCompActive = bOffLineBrakeComp;

    // =========================================================================
    // CONSTRAINT 4: v_thermal_envelope — Single Universal Thermal-Grip Curve
    // (ZERO Car.bGT3 gating; merges all 4 legacy overlapping rear-flash caps!)
    // =========================================================================
    const double ThermalGripScale = In.EffectiveThermal.bValid
        ? FMath::Clamp(0.5 * (In.EffectiveThermal.FrontGripScale + In.EffectiveThermal.RearGripScale), 0.76, 1.04) : 1.0;
    const double ThermalPaceScale = FMath::Clamp(ActiveRacecraft.ThermalPaceScale, 0.94, 1.005);
    const double ThermalConservatism = FMath::Clamp(ActiveRacecraft.ThermalGripConservatism, 0.91, 1.0);
    const double CornerThermalBlend = SmoothStepRange(0.0020, 0.0060, LocalCurv);
    const double EffectiveThermalPaceScale = FMath::Lerp(1.0, ThermalPaceScale, CornerThermalBlend);

    const bool bRearFlashHot = In.EffectiveThermal.bValid && (In.EffectiveThermal.RearMaxFlashC > RearFlashOnsetC);
    double HotRearCornerScale = 1.0;
    if (bRearFlashHot && CornerThermalBlend > 1.e-4)
    {
        const double SevereExcessC = FMath::Max(0.0, In.EffectiveThermal.RearMaxFlashC - SevereFlashOnsetC);
        const double PhysRearScale = FMath::Sqrt(FMath::Clamp(In.EffectiveThermal.RearGripScale, 0.70, 1.0));
        const double FlashCurveScale = 1.0
            - HotRearGoalSlopePerC * (In.EffectiveThermal.RearMaxFlashC - RearFlashOnsetC)
            - SevereFlashGoalSlopePerC * SevereExcessC;
        HotRearCornerScale = FMath::Lerp(1.0,
            FMath::Clamp(FMath::Min(PhysRearScale, FlashCurveScale), HotRearGoalMinScale, 1.0),
            CornerThermalBlend);
    }
    const double VThermalEnvelope = VPlan * EffectiveThermalPaceScale * HotRearCornerScale;
    Out.VThermalEnvelopeMps = VThermalEnvelope;

    // Combine non-traffic envelopes first (PlanGoalMps) so continuous follower blends cleanly.
    const double PlanGoalMps = FMath::Min3(VGripEllipse, VBrakeKinematic, VThermalEnvelope);

    // =========================================================================
    // CONSTRAINT 3: v_gap_ttc — Unified Traffic Following + P0-05 240 m Yellow Flag
    // =========================================================================
    const bool bContinuousFollowActive = ActiveRacecraft.bActive
        && ActiveRacecraft.bHasContinuousFollow
        && (ActiveRacecraft.FollowLaneWeight > 0.01);

    double RawRacecraftCap = (ActiveRacecraft.bActive && ActiveRacecraft.LongitudinalSpeedCapMps > 0.0)
        ? ActiveRacecraft.LongitudinalSpeedCapMps : 0.0;

    // P0-05: 240 m Yellow-Flag Blocked-Track Kinematic Stopping Distance Constraint
    bool bYellowFlagEmergency = false;
    if (ActiveRacecraft.bActive && ActiveRacecraft.bYellowFlagBlocked && ActiveRacecraft.YellowFlagStopGapM < YellowFlagScanWindowM)
    {
        const double EffBrkDecel = In.Capability.bValid
            ? FMath::Max(6.0, In.Capability.EffectiveBrakeDecelMps2 * BrakeMarginScale)
            : FMath::Max(6.0, (Car.BrakeCapacityN(FMath::Max(15.0, V)) / FMath::Max(100.0, Car.Mass)) * Profile.BrakeUse * BrakeMarginScale);
        const double YellowCapMps = ComputeYellowFlagSpeedCapMps(
            ActiveRacecraft.YellowFlagStopGapM, V, ActiveRacecraft.YellowFlagObstacleSpeedMps, EffBrkDecel);
        const double StopDistM = ComputeYellowFlagStopDistM(V, EffBrkDecel);
        if (RawRacecraftCap <= 0.0 || YellowCapMps < RawRacecraftCap)
        {
            RawRacecraftCap = YellowCapMps;
        }
        if (ActiveRacecraft.YellowFlagStopGapM <= StopDistM + YellowFlagEmergencyPadM)
        {
            bYellowFlagEmergency = true;
        }
    }

    const double HardBufNow = FMath::Clamp(0.052 * V, 1.85, (V > 76.0) ? 3.85 : 2.95);
    const bool bEmergencyFollowCap = bYellowFlagEmergency || (ActiveRacecraft.bActive
        && ActiveRacecraft.bHasLongitudinalLead
        && ((ActiveRacecraft.InlineTtcS < 0.75)
            || (ActiveRacecraft.InlineTtcS < 1.35 && ActiveRacecraft.FollowAccelCmdMps2 < -12.0
                && RawRacecraftCap > 0.0 && V > RawRacecraftCap + 3.5)
            || (ActiveRacecraft.InlineBumperGapM < HardBufNow + 0.40 && ActiveRacecraft.GapErrorM < -1.0)
            || (!ActiveRacecraft.bHasContinuousFollow && RawRacecraftCap > 0.0 && RawRacecraftCap < PlanGoalMps
                && (ActiveRacecraft.GapErrorM < -2.0 || V > RawRacecraftCap + 2.5))));

    double VGapTtc = PlanGoalMps;
    double AppliedRacecraftCap = 0.0;
    if (RawRacecraftCap > 0.0 && RawRacecraftCap < PlanGoalMps)
    {
        if (bEmergencyFollowCap)
        {
            State.SmoothedFollowCapMps = RawRacecraftCap;
        }
        else
        {
            if (State.SmoothedFollowCapMps <= 0.0)
                State.SmoothedFollowCapMps = FMath::Max(V, PlanGoalMps);
            const double LeadBrakeSlewW = FMath::Max(
                SmoothStepRange(3.5, 10.0, -ActiveRacecraft.LeadAccelMps2),
                SmoothStepRange(2.0, 6.0, V - RawRacecraftCap));
            const double MaxDrop = FMath::Lerp(14.0, 42.0, LeadBrakeSlewW) * SafeDt;
            State.SmoothedFollowCapMps += FMath::Clamp(RawRacecraftCap - State.SmoothedFollowCapMps, -MaxDrop, 18.0 * SafeDt);
        }
        if (State.SmoothedFollowCapMps < PlanGoalMps)
        {
            VGapTtc = State.SmoothedFollowCapMps;
            AppliedRacecraftCap = State.SmoothedFollowCapMps;
        }
    }
    else if (State.SmoothedFollowCapMps > 0.0)
    {
        State.SmoothedFollowCapMps += 18.0 * SafeDt;
        if (State.SmoothedFollowCapMps >= PlanGoalMps - 0.05)
            State.SmoothedFollowCapMps = 0.0;
        else
        {
            VGapTtc = State.SmoothedFollowCapMps;
            AppliedRacecraftCap = State.SmoothedFollowCapMps;
        }
    }

    // Final unified 4-constraint arbitration:
    const double Goal = FMath::Min(PlanGoalMps, VGapTtc);
    Out.VGapTtcMps = VGapTtc;
    Out.VGoalMps = Goal;
    Out.TargetKph = Goal * 3.6;
    Out.PlannedSpeedMps = FMath::Min(VPlan, VBrakeKinematic);
    Out.RacecraftSpeedCapMps = AppliedRacecraftCap;

    // =========================================================================
    // ACCELERATION COMMAND, JERK FILTER & FRICTION-CIRCLE PEDAL ACTUATION
    // =========================================================================
    double EffectiveAccelPlan = AccelPlan;
    if (bOffLineBrakeComp && V >= OffLineSpeedCap - 1.5)
    {
        EffectiveAccelPlan = FMath::Min(EffectiveAccelPlan, 0.0);
    }

    constexpr double SpeedFeedbackGainPerS = 2.2;
    const double RawPlanCmdAccelMps2 = EffectiveAccelPlan + SpeedFeedbackGainPerS * ((bContinuousFollowActive ? PlanGoalMps : Goal) - V);
    double RawCmdAccelMps2 = RawPlanCmdAccelMps2;
    if (bYellowFlagEmergency)
    {
        const double EffBrkDecel = In.Capability.bValid ? In.Capability.EffectiveBrakeDecelMps2 : 14.0;
        const double ReqDecel = FMath::Clamp(
            (ActiveRacecraft.YellowFlagObstacleSpeedMps * ActiveRacecraft.YellowFlagObstacleSpeedMps - V * V)
                / FMath::Max(2.0, 2.0 * FMath::Max(1.0, ActiveRacecraft.YellowFlagStopGapM - YellowFlagStopPadM)),
            -EffBrkDecel, 0.0);
        RawCmdAccelMps2 = FMath::Min(RawCmdAccelMps2, FMath::Min(ReqDecel, SpeedFeedbackGainPerS * (Goal - V)));
    }
    else if (bContinuousFollowActive)
    {
        const double LaneW = FMath::Clamp(ActiveRacecraft.FollowLaneWeight, 0.0, 1.0);
        double FollowCmd = FMath::Clamp(ActiveRacecraft.FollowAccelCmdMps2, -18.5, 12.0);
        if (bEmergencyFollowCap && AppliedRacecraftCap > 0.0)
        {
            FollowCmd = FMath::Min(FollowCmd, SpeedFeedbackGainPerS * (Goal - V));
        }
        const bool bSafeStraightSurplus = (LocalCurv < 0.0025)
            && (RawPlanCmdAccelMps2 >= 0.0)
            && (ActiveRacecraft.GapErrorM > 2.0)
            && (RawRacecraftCap <= 0.0 || V < RawRacecraftCap - 1.5)
            && !bEmergencyFollowCap;
        if (bSafeStraightSurplus && FollowCmd < 0.0) FollowCmd = 0.0;
        RawCmdAccelMps2 = FMath::Min(RawPlanCmdAccelMps2, FMath::Lerp(RawPlanCmdAccelMps2, FMath::Min(RawPlanCmdAccelMps2, FollowCmd), LaneW));
    }
    else if (AppliedRacecraftCap > 0.0)
    {
        const double RawFollowAccel = ActiveRacecraft.LeadAccelMps2 + 0.45 * FMath::Clamp(ActiveRacecraft.GapErrorM, -4.0, 4.0);
        const double FollowAccelCeiling = ActiveRacecraft.bHasLongitudinalLead
            ? ((ActiveRacecraft.LeadAccelMps2 < -0.5) ? FMath::Clamp(RawFollowAccel, -18.0, 0.0) : FMath::Max(0.0, RawFollowAccel))
            : 0.0;
        RawCmdAccelMps2 = FMath::Min(EffectiveAccelPlan, FollowAccelCeiling) + SpeedFeedbackGainPerS * (Goal - V);
    }

    const bool bInCornerTurn = LocalCurv > 0.0015 || FMath::Abs(In.YawRate) > 0.08;
    if (!State.bHasDriven)
    {
        State.FilteredCmdAccelMps2 = RawCmdAccelMps2;
    }
    else
    {
        double MaxJerkMps3 = 11.5 * 9.81;
        double ResponsePerS = In.bShiftActive ? 8.0 : 18.0;
        if (bEmergencyFollowCap)
        {
            MaxJerkMps3 = 18.0 * 9.81;
            ResponsePerS = 30.0;
        }
        else if (bContinuousFollowActive && ActiveRacecraft.FollowLaneWeight > 0.15)
        {
            const double BrakeUrgencyW = FMath::Max(
                SmoothStepRange(3.5, 9.5, -ActiveRacecraft.LeadAccelMps2),
                SmoothStepRange(4.0, 9.5, -RawCmdAccelMps2));
            if (bInCornerTurn)
            {
                MaxJerkMps3 = FMath::Lerp((RawCmdAccelMps2 < State.FilteredCmdAccelMps2) ? 38.0 : 48.0, 105.0, BrakeUrgencyW);
                ResponsePerS = In.bShiftActive ? 8.0 : FMath::Lerp(12.0, 26.0, BrakeUrgencyW);
            }
            else
            {
                MaxJerkMps3 = FMath::Lerp(65.0, 15.0 * 9.81, BrakeUrgencyW);
                ResponsePerS = In.bShiftActive ? 8.0 : FMath::Lerp(16.0, 40.0, BrakeUrgencyW);
            }
        }
        else
        {
            MaxJerkMps3 = 12.0 * 9.81;
            ResponsePerS = (RawCmdAccelMps2 < -4.0) ? 45.0 : (In.bShiftActive ? 8.0 : 18.0);
        }
        const double NextAccel = FMath::FInterpTo(State.FilteredCmdAccelMps2, RawCmdAccelMps2, SafeDt, ResponsePerS);
        State.FilteredCmdAccelMps2 += FMath::Clamp(NextAccel - State.FilteredCmdAccelMps2, -MaxJerkMps3 * SafeDt, MaxJerkMps3 * SafeDt);
    }

    const double LocalGrade = bHasPlanSamples
        ? FMath::Lerp(SharedPlan.Samples[I].Grade, SharedPlan.Samples[J].Grade, Fraction) : 0.0;
    const double GravityResistN = (FMath::Abs(LocalGrade) > 1.e-5)
        ? (Car.Mass * 9.81 * FMath::Sin(FMath::Atan(LocalGrade))) : 0.0;

    TourBrakePlanner::FBrakeEnvelope PeakLatEnv = Car.BuildBrakeEnvelope();
    PeakLatEnv.LateralUse = FMath::Clamp(FMath::Max(Profile.LateralUse * 1.04, 0.95) * ThermalGripScale * ThermalConservatism, 0.72, 1.00);
    PeakLatEnv.DownforceUse = Profile.DownforceUse * DirtyAirDownforceScale;
    double PeakLatMps2 = FMath::Max(1.0, TourBrakePlanner::LateralAccelG(PeakLatEnv, V, 1.0) * 9.81);
    if (bHasPlanSamples)
    {
        const double LocalCamberRad = FMath::Lerp(SharedPlan.Samples[I].CamberRad, SharedPlan.Samples[J].CamberRad, Fraction);
        const double LocalSignedK = FMath::Lerp(SharedPlan.Samples[I].SignedCurvatureInvM, SharedPlan.Samples[J].SignedCurvatureInvM, Fraction);
        if (FMath::Abs(LocalCamberRad) > 1.e-5 || FMath::Abs(LocalVertK) > 1.e-6 || FMath::Abs(LocalGrade) > 1.e-5)
        {
            const double SlopeRad = FMath::Atan(LocalGrade);
            const double CosSlope = FMath::Cos(SlopeRad);
            const double PhiInward = (FMath::Abs(LocalSignedK) > 1.e-5)
                ? ((LocalSignedK > 0.0) ? LocalCamberRad : -LocalCamberRad) : 0.0;
            const double SinPhiIn = FMath::Sin(PhiInward);
            const double CosPhiIn = FMath::Max(0.5, FMath::Cos(PhiInward));
            const double GNorm = FMath::Clamp(CosSlope * FMath::Cos(LocalCamberRad) + (V * V * (LocalVertK + LocalCurv * SinPhiIn)) / 9.81, 0.45, 1.85);
            PeakLatMps2 = FMath::Max(1.0, (PeakLatMps2 * GNorm + 9.81 * CosSlope * SinPhiIn) / CosPhiIn);
        }
    }

    const double RearStabilityW = 1.0 - SmoothStepRange(Profile.RearSlipDeadbandRad, Profile.RearSlipDeadbandRad + 0.045, FMath::Abs(In.RearSlip));
    const double dSideDtMps2 = (State.bHasDriven && SafeDt <= 0.15)
        ? FMath::Clamp((In.SideMps - State.PrevSideMps) / SafeDt, -35.0, 35.0) * RearStabilityW : 0.0;
    State.PrevSideMps = In.SideMps;
    const double RawLatMps2 = FMath::Abs(In.ForwardV * In.YawRate + dSideDtMps2);
    const double RawFrontSlipAbs = FMath::Abs(In.FrontSlip);
    if (!State.bHasDriven)
    {
        State.FilteredLatAccelMps2 = RawLatMps2;
        State.FilteredFrontSlipAbs = RawFrontSlipAbs;
    }
    else
    {
        State.FilteredLatAccelMps2 = FMath::FInterpTo(State.FilteredLatAccelMps2, RawLatMps2, SafeDt, 12.0);
        State.FilteredFrontSlipAbs = FMath::FInterpTo(State.FilteredFrontSlipAbs, RawFrontSlipAbs, SafeDt, 12.0);
    }

    const double CornerScrubSin = FMath::Sin(FMath::Min(0.14,
        0.50 * FMath::Abs(In.FilteredSteerRad)
        + 0.45 * FMath::Max(FMath::Abs(In.RearSlip), State.FilteredFrontSlipAbs * 0.45)));
    const double HardBrakeScrubScale = FMath::Lerp(1.0, 0.65, SmoothStepRange(2.5, 6.0, -State.FilteredCmdAccelMps2));
    const double CornerScrubDragN = Car.Mass * State.FilteredLatAccelMps2 * CornerScrubSin * HardBrakeScrubScale;

    const double RLat = FMath::Clamp(State.FilteredLatAccelMps2 / PeakLatMps2, 0.0, 1.0);
    // Physical RWD/ICE engine-braking maintenance compensation derived from DrivenGripFraction (no Car.bGT3).
    const bool bIsRwdCombustion = (Car.DrivenGripFraction < 0.75) && (Car.AvailableDCWatts <= 1.0);
    const bool bAllowIceMaintComp = bIsRwdCombustion && bInCornerTurn
        && (V > 26.0) && (LocalCurv < 0.022)
        && (!bContinuousFollowActive || ActiveRacecraft.GapErrorM > 0.25)
        && (V <= Goal + 0.20);
    const double IceMaintCornerW = bAllowIceMaintComp
        ? (SmoothStepRange(26.0, 32.0, V)
            * SmoothStepRange(0.35, 0.72, RLat)
            * (1.0 - SmoothStepRange(1.4, 2.8, -State.FilteredCmdAccelMps2))) : 0.0;
    const double IceCornerEngineDragN = IceMaintCornerW * FMath::Lerp(540.0, 420.0, FMath::Clamp((V - 26.0) / 34.0, 0.0, 1.0));
    const double Force = Car.Mass * State.FilteredCmdAccelMps2 + Car.Resistance(V) + GravityResistN + CornerScrubDragN + IceCornerEngineDragN;

    constexpr double ForceDeadbandN = 35.0;
    const double EngineCoastN = bIsRwdCombustion
        ? FMath::Lerp(1050.0, 600.0, FMath::Clamp((V - 20.0) / 55.0, 0.0, 1.0))
        : (Car.bUltra ? 260.0 : ForceDeadbandN);
    const bool bAlreadyBraking = State.bHasDriven && (State.PrevBrake > 0.015);
    const double BrakeOnsetHysN = bAlreadyBraking
        ? 80.0 : (bInCornerTurn ? 320.0 : 220.0);
    const double PlanBrakeW = SmoothStepRange(0.8, 2.4, -AccelPlan);
    const double CmdBrakeW = SmoothStepRange(2.2, 4.4, -State.FilteredCmdAccelMps2);
    const double StrongBrakeW = FMath::Max(PlanBrakeW, CmdBrakeW);
    const double FollowZone1W = bContinuousFollowActive
        ? FMath::Clamp(ActiveRacecraft.FollowLaneWeight, 0.0, 1.0) : 0.0;
    const double FullCoastThresholdN = FMath::Lerp(EngineCoastN + BrakeOnsetHysN, ForceDeadbandN, StrongBrakeW);
    const double Zone1BrakeThresholdN = bEmergencyFollowCap
        ? ForceDeadbandN
        : FMath::Lerp(ForceDeadbandN, FullCoastThresholdN, FollowZone1W);

    double BrakeCapN = Car.BrakeCapacityN(V) * ThermalGripScale * ThermalConservatism;
    if (LiveDraft > 0.01 && (Car.bUltra || Car.BrakeTorqueFrontNm > 0.0))
    {
        TourBrakePlanner::FBrakeEnvelope DraftBrakeEnv = Car.BuildBrakeEnvelope();
        DraftBrakeEnv.BrakeUse = 1.0;
        DraftBrakeEnv.DownforceUse = DirtyAirDownforceScale;
        const auto DraftDecel = TourBrakePlanner::DecelAtSpeed(DraftBrakeEnv, V, 1.0);
        BrakeCapN = FMath::Max(1000.0, (DraftDecel.FrontTireN + DraftDecel.RearTireN) * ThermalGripScale * ThermalConservatism);
    }
    const double RawBrake = (Force < -Zone1BrakeThresholdN)
        ? FMath::Clamp((-Force - Zone1BrakeThresholdN) / BrakeCapN, 0.0, Profile.MaxBrakePedal) : 0.0;
    const double EarlyShedShare = FMath::Clamp(1.0 - 1.12 * RLat, 0.0, 1.0);
    const double FollowBrakeRescue = bContinuousFollowActive
        ? SmoothStepRange(3.5, 7.5, -ActiveRacecraft.FollowAccelCmdMps2) : 0.0;
    const double SkillRescueCap = FMath::Clamp(Profile.TrailBrakeBlend * 1.18, 0.22, 1.0);
    const double OverspeedRescueBlend = FMath::Max(FMath::Clamp((V - Goal - 0.65) / 1.60, 0.0, 1.0) * SkillRescueCap, FollowBrakeRescue);
    const double SevereOverspeedW = FMath::Max(FMath::Clamp((V - Goal - 2.40) / 1.80, 0.0, 1.0), FollowBrakeRescue);
    const double EffectiveTrailExp = FMath::Lerp(Profile.TrailBrakeExponent, 0.50, SevereOverspeedW);
    const double RescueEllipseShare = FMath::Pow(FMath::Max(0.0, 1.0 - RLat * RLat), EffectiveTrailExp);
    const double EffectiveTrailBlend = FMath::Lerp(Profile.TrailBrakeBlend, FMath::Max(SkillRescueCap, SevereOverspeedW), OverspeedRescueBlend);
    const double ActiveTrailShare = FMath::Lerp(EarlyShedShare, RescueEllipseShare, EffectiveTrailBlend);
    const double CollisionBrakeUrgencyW = bEmergencyFollowCap ? 1.0
        : ((bContinuousFollowActive && ActiveRacecraft.bHasLongitudinalLead
            && ActiveRacecraft.FollowAccelCmdMps2 < -8.0 && V > Goal + 2.0)
            ? ((1.0 - SmoothStepRange(0.75, 1.35, ActiveRacecraft.InlineTtcS))
                * SmoothStepRange(8.0, 16.0, -ActiveRacecraft.FollowAccelCmdMps2))
            : 0.0);
    const double EmergencyTrailFloor = CollisionBrakeUrgencyW
        * FMath::Lerp(1.0, 0.70, FMath::Clamp((RLat - 0.45) / 0.45, 0.0, 1.0));
    const double BrakeCeiling = Profile.MaxBrakePedal * FMath::Max3(ActiveTrailShare, EmergencyTrailFloor, FMath::Max(WashoutBrakeFloor, In.CbfBrakeFloor));

    const double RearBrakeScale = FMath::Clamp((Profile.SlipReserveStartRad + 0.055 - FMath::Abs(In.RearSlip)) / 0.06, 0.35, 1.0);
    const double FrontBrakeRelief = (bInCornerTurn && V > 12.0 && RLat > 0.72 && State.FilteredFrontSlipAbs > Profile.PeakFrontSlipRad)
        ? FMath::Clamp((Profile.PeakFrontSlipRad * 1.45 - State.FilteredFrontSlipAbs) / (Profile.PeakFrontSlipRad * 0.45), 0.55, 1.0) : 1.0;
    double TargetBrake = FMath::Min(RawBrake, BrakeCeiling) * RearBrakeScale * FrontBrakeRelief;
    if (In.bShiftActive && State.PrevBrake > 0.05)
    {
        TargetBrake = FMath::Lerp(TargetBrake, State.PrevBrake, 0.65);
    }

    // Progressive friction-circle exit throttle modulation (single thermal & universal P/m yaw-guard curve!).
    const double HighLatBlend = FMath::Clamp((RLat - 0.68) / 0.32, 0.0, 1.0);
    const double ExitShare = FMath::Sqrt(FMath::Max(0.0, 1.0 - FMath::Square(RLat * 0.92)));
    const double RearDownN = 0.5 * 1.225 * V * V * Car.BaseClA * Profile.DownforceUse * (1.0 - Car.FrontAeroBalance);
    const double DrivenLoadN = Car.Mass * 9.81 * Car.DrivenGripFraction + RearDownN;
    const double AttackExitGripUse = (bAttackPushActive && (!In.EffectiveThermal.bValid || In.EffectiveThermal.RearMaxFlashC < 122.0))
        ? FMath::Min(0.985, Profile.ThrottleGripUse * 1.03) : Profile.ThrottleGripUse;
    const double DrivenGripN = FMath::Max(1000.0, DrivenLoadN * Car.DriveGrip * AttackExitGripUse);
    const double DriveExcessRatio = Car.Drive(V) / DrivenGripN;
    const double SurplusBlend = FMath::Clamp((DriveExcessRatio - FMath::Max(0.25, ExitShare)) / 0.45, 0.0, 1.0);
    const double TractionMod = FMath::Lerp(1.0, FMath::Max(0.40, ExitShare), HighLatBlend * SurplusBlend);

    const double ThrottleSlip = In.Stress;
    const double RearFlashHeatW = In.EffectiveThermal.bValid ? SmoothStepRange(122.0, 152.0, In.EffectiveThermal.RearMaxFlashC) : 0.0;
    const double SlipGain = FMath::Lerp(6.5, 10.5, RearFlashHeatW);
    const double SlipStartRad = Profile.SlipReserveStartRad - 0.008 - 0.018 * RearFlashHeatW;

    // Single universal hot-rear-flash throttle stability curve (no duplicate >130C cap, no Car.bGT3!).
    double RearFlashStabilityThrottleScale = 1.0;
    const double AbsRearSlipRad = FMath::Abs(In.RearSlip);
    if (bRearFlashHot && AbsRearSlipRad > HotRearSlipOnsetRad)
    {
        const double FormulaScale = FMath::Clamp(
            1.0 - HotRearThrottleSlopePerC * (In.EffectiveThermal.RearMaxFlashC - RearFlashOnsetC),
            HotRearThrottleMinScale, 1.0);
        const double SlipEngageW = SmoothStepRange(HotRearSlipOnsetRad, HotRearSlipFullRad, AbsRearSlipRad);
        RearFlashStabilityThrottleScale = FMath::Lerp(1.0, FormulaScale, SlipEngageW);
    }

    // Single universal power-to-weight yaw-guard throttle floor (ZERO !Car.bGT3 branch, replaces 5 PowerNorm* constants!).
    const double PowerToWeight = In.Capability.bValid
        ? FMath::Max(100.0, In.Capability.PowerToWeightWPerKg)
        : (FMath::Max(Car.Power, Car.AvailableDCWatts) / FMath::Max(100.0, Car.Mass));
    const double UniversalYawThrottleFloor = FMath::Clamp(
        YawGuardThrottleFloorBase * FMath::Min(1.0, YawGuardRefPowerToWeight / PowerToWeight),
        YawGuardThrottleFloorMin, YawGuardThrottleFloorBase);
    const double HighSpeedOversteerThrottleScale = FMath::Lerp(1.0, UniversalYawThrottleFloor, In.HighSpeedYawGuardW);

    const double SlipThrottleScale = FMath::Clamp(1.0 - FMath::Max(0.0, ThrottleSlip - SlipStartRad) * SlipGain, 0.0, 1.0)
        * RearFlashStabilityThrottleScale * HighSpeedOversteerThrottleScale;
    const double FrontPushLift = (In.OutwardErrM > 0.95 && (In.FrontUndersteerExcessRad > 0.012 || FMath::Abs(In.FrontSlip) > Profile.PeakFrontSlipRad))
        ? FMath::Clamp(1.0 - (In.OutwardErrM - 0.95) * 0.50, 0.25, 1.0) : 1.0;

    const bool bBrakeInterlock = (TargetBrake > 0.005) || (State.bHasDriven && State.PrevBrake > 0.002);
    double RawPedal = (bBrakeInterlock || Force <= ForceDeadbandN) ? 0.0 : Car.Pedal(Force - ForceDeadbandN, V);
    if (!bBrakeInterlock && AccelPlan >= -0.05 && V < Goal - 0.6 && RawPedal > 0.35)
    {
        RawPedal = FMath::Clamp(RawPedal + FMath::Clamp((Goal - V - 0.6) * 0.18, 0.0, 0.35), 0.0, 1.0);
    }
    const double MistakeThrottleScale = FMath::Clamp(ActiveRacecraft.MistakeExitThrottleScale, 0.58, 1.0);
    const double HumanExitThrottleScale = FMath::Clamp(HumanVar.ExitThrottleScale, 0.85, 1.0);
    double TargetThrottle = RawPedal * TractionMod * SlipThrottleScale * FrontPushLift * In.CbfThrottleScale * MistakeThrottleScale * HumanExitThrottleScale;

    if (In.ActiveGravelFraction > TourDrive::AiSurfaceActiveThreshold)
    {
        const double GravelCap = FMath::Lerp(1.0, TourDrive::AiGravelThrottleCap, In.ActiveGravelFraction);
        TargetThrottle = FMath::Min(TargetThrottle, GravelCap);
        if (!bBrakeInterlock && TargetBrake <= 0.01 && V < TourDrive::AiGravelEscapeSpeedMps)
        {
            TargetThrottle = FMath::Max(TargetThrottle, FMath::Min(GravelCap, 0.35 * In.ActiveGravelFraction));
        }
    }

    // Smooth asymmetric pedal shaping with mutual-exclusion interlock.
    if (!State.bHasDriven)
    {
        State.PrevThrottle = TargetThrottle;
        State.PrevBrake = TargetBrake;
        State.TimeSinceThrottleS = (State.PrevThrottle > 0.08) ? 0.0 : 1.0;
        State.TimeSinceBrakeS = (State.PrevBrake > 0.05) ? 0.0 : 1.0;
        State.bHasDriven = true;
    }
    else
    {
        State.TimeSinceThrottleS = (State.PrevThrottle > 0.08) ? 0.0 : (State.TimeSinceThrottleS + SafeDt);
        State.TimeSinceBrakeS = (State.PrevBrake > 0.05) ? 0.0 : (State.TimeSinceBrakeS + SafeDt);

        const bool bHeavyBrakingOnset = (TargetBrake > 0.30) && (RawCmdAccelMps2 < -6.0);
        const bool bWasOnThrottle = State.PrevThrottle > (bContinuousFollowActive ? 0.03 : 0.05);
        if (TargetBrake > 0.01)
        {
            if (bEmergencyFollowCap || !bContinuousFollowActive || bHeavyBrakingOnset)
                State.PrevThrottle = 0.0;
            else
            {
                State.PrevThrottle = FMath::Max(0.0, State.PrevThrottle - 28.0 * SafeDt);
                if (State.PrevThrottle < 0.02) State.PrevThrottle = 0.0;
            }
        }
        else
        {
            const double ThrottleRate = TargetThrottle > State.PrevThrottle ? Profile.ThrottleRampPerS : 22.0;
            State.PrevThrottle = FMath::Clamp(
                State.PrevThrottle + FMath::Clamp(TargetThrottle - State.PrevThrottle, -ThrottleRate * SafeDt, ThrottleRate * SafeDt), 0.0, 1.0);
        }

        const bool bCornerCoastDwell = bContinuousFollowActive && bInCornerTurn && !bEmergencyFollowCap
            && (AccelPlan > -3.5) && (ActiveRacecraft.LeadAccelMps2 > -3.5)
            && (State.TimeSinceThrottleS < 0.06) && (TargetBrake < 0.08);
        const double EffectiveTargetBrake = ((bWasOnThrottle || bCornerCoastDwell) && !bEmergencyFollowCap) ? 0.0 : TargetBrake;
        const bool bSmallMidCornerRipple = bInCornerTurn && !bEmergencyFollowCap
            && State.PrevBrake > 0.03 && EffectiveTargetBrake > State.PrevBrake
            && (EffectiveTargetBrake - State.PrevBrake) < 0.12;
        const double CornerBrakeAttack = bContinuousFollowActive
            ? FMath::Lerp(3.2, 7.2, FMath::Clamp(EffectiveTargetBrake / 0.55, 0.0, 1.0)) : 10.0;
        const double HeavyBrakeBoost = SmoothStepRange(6.0, 11.0, -RawCmdAccelMps2);
        const double BrakeAttackRate = bEmergencyFollowCap ? 26.0
            : (bSmallMidCornerRipple ? 1.8 : (bInCornerTurn ? FMath::Lerp(CornerBrakeAttack, 15.0, HeavyBrakeBoost) : 20.0));
        const double BrakeRate = EffectiveTargetBrake > State.PrevBrake ? BrakeAttackRate : Profile.BrakeReleaseRatePerS;
        State.PrevBrake = FMath::Clamp(
            State.PrevBrake + FMath::Clamp(EffectiveTargetBrake - State.PrevBrake, -BrakeRate * SafeDt, BrakeRate * SafeDt), 0.0, 1.0);
        if (State.PrevBrake < 0.002 && EffectiveTargetBrake <= 0.002) State.PrevBrake = 0.0;
        if (State.PrevBrake > 0.0) State.PrevThrottle = 0.0;
        State.SteadyBrakeTimeS = (State.PrevBrake >= 0.50) ? (State.SteadyBrakeTimeS + SafeDt)
            : ((State.PrevBrake < 0.35) ? 0.0 : State.SteadyBrakeTimeS);
    }

    Out.Throttle = float(State.PrevThrottle);
    Out.Brake = float(State.PrevBrake);
    Out.LateralUtilRatio = RLat;
    Out.TrailBrakeShare = ActiveTrailShare;
    Out.bTrailBraking = (Out.Brake > 0.05f) && (RLat > 0.12);
    return Out;
}

FCooldownCruiseOutput FTourAILongitudinalArbitrator::EvaluateCooldownCruise(const FCooldownCruiseInput& In)
{
    using namespace LongitudinalCal;

    FCooldownCruiseOutput Out;
    const double MaxCruiseMps = FMath::Max(10.0, In.MaxCruiseSpeedKph / 3.6);
    const double V = FMath::Max(0.0, In.SpeedMps);
    double SafeCornerSpeedMps = MaxCruiseMps;
    double EmergencyBrakeDemand = 0.0;

    // 1. Sample SharedHighBrakePlan across [0..210 m] ahead so 270+ kph finish crossings into T1
    //    always brake cleanly before corner entry (ZERO Silverstone/track hardcoding!).
    const double SafeEmergDecel = FMath::Clamp(In.EffectiveBrakeDecelMps2 * 0.55, 5.5, 10.5);
    if (In.SharedPlan && In.SharedPlan->IsValid() && In.Route && In.Route->Length > 100.0)
    {
        const int32 NS = In.SharedPlan->Samples.Num();
        const double TrackLenM = (In.SharedPlan->CenterlineLengthM > 1.0)
            ? In.SharedPlan->CenterlineLengthM : (In.Route->Length * 0.01);
        const double BaseStationM = WrapStationPositiveM(In.RoadAlongCm * 0.01, TrackLenM);

        auto SamplePlanSpeedAtM = [&](double QueryStationM) -> double
        {
            const double WrappedM = WrapStationPositiveM(QueryStationM, TrackLenM);
            const double QueryCm = WrappedM * 100.0;
            const int32 Idx0 = FMath::Clamp(In.Route->SampleIndex(QueryCm), 0, NS - 1);
            const int32 Idx1 = (Idx0 + 1) % NS;
            const double SegCm = In.Route->Stations[Idx0 + 1] - In.Route->Stations[Idx0];
            const double Alpha = (SegCm > 1.e-3)
                ? FMath::Clamp((QueryCm - In.Route->Stations[Idx0]) / SegCm, 0.0, 1.0) : 0.0;
            return FMath::Lerp(In.SharedPlan->Samples[Idx0].TargetSpeedMps,
                In.SharedPlan->Samples[Idx1].TargetSpeedMps, Alpha);
        };

        const double LocalPlanV = SamplePlanSpeedAtM(BaseStationM) * CooldownCornerSafetyScale;
        SafeCornerSpeedMps = FMath::Min(SafeCornerSpeedMps, LocalPlanV);

        const double CooldownAdaptiveHorizonM = FMath::Clamp(
            ComputeAdaptiveBrakeLookaheadM(V, FMath::Max(5.0, In.EffectiveBrakeDecelMps2 * CooldownEmergencyBrakeCap)),
            CooldownLookaheadHorizonM,
            AdaptiveBrakeLookaheadMaxM);
        for (double LookM = CooldownLookaheadStepM; LookM <= CooldownAdaptiveHorizonM; LookM += CooldownLookaheadStepM)
        {
            const double RawFutCornerV = SamplePlanSpeedAtM(BaseStationM + LookM) * CooldownCornerSafetyScale;
            const double FutCruiseV = FMath::Min(MaxCruiseMps, RawFutCornerV);
            // Smooth comfortable cruise envelope (<= 0.25 g).
            const double VComfortHere = FMath::Sqrt(FutCruiseV * FutCruiseV + 2.0 * CooldownComfortDecelMps2 * LookM);
            SafeCornerSpeedMps = FMath::Min(SafeCornerSpeedMps, VComfortHere);

            // Emergency corner safety envelope compares ONLY against the real physical corner speed RawFutCornerV
            // (never clamping to 115 kph!), so straight-line 130->115 kph cooldown stays gentle <= 0.25 g
            // while 270+ kph finish crossings approaching tight T1 smoothly engage up to 0.55f safety braking!
            if (V > RawFutCornerV + 1.5)
            {
                const double ReqDecelMps2 = (V * V - RawFutCornerV * RawFutCornerV) / FMath::Max(8.0, 2.0 * (LookM - 6.0));
                if (ReqDecelMps2 > CooldownComfortDecelMps2 * 1.15)
                {
                    const double RawEmerg = FMath::Clamp(ReqDecelMps2 / FMath::Max(6.0, In.EffectiveBrakeDecelMps2), 0.0, CooldownEmergencyBrakeCap);
                    EmergencyBrakeDemand = FMath::Max(EmergencyBrakeDemand, RawEmerg);
                }
            }
        }
    }
    else if (In.Route && In.Route->Length > 100.0 && In.Route->Points.Num() >= 4)
    {
        // Generic geometry-only curvature fallback (zero track-specific constants).
        const double TrackLenCm = In.Route->Length;
        for (double LookM = 0.0; LookM <= 160.0; LookM += 20.0)
        {
            const FVector2D P0 = In.Route->At(In.RoadAlongCm + LookM * 100.0 - 1200.0);
            const FVector2D P1 = In.Route->At(In.RoadAlongCm + LookM * 100.0);
            const FVector2D P2 = In.Route->At(In.RoadAlongCm + LookM * 100.0 + 1200.0);
            const FVector2D A = P1 - P0;
            const FVector2D B = P2 - P1;
            const double Den = A.Size() * B.Size() * (A + B).Size();
            const double K = (Den > 1.e-3) ? (200.0 * FMath::Abs(FVector2D::CrossProduct(A, B)) / Den) : 0.0;
            const double CornerV = FMath::Sqrt(7.2 / FMath::Max(1.e-4, K));
            const double VHere = FMath::Sqrt(CornerV * CornerV + 2.0 * CooldownComfortDecelMps2 * LookM);
            SafeCornerSpeedMps = FMath::Min(SafeCornerSpeedMps, VHere);
            if (LookM > 5.0 && V > CornerV + 1.5)
            {
                const double ReqDecel = (V * V - CornerV * CornerV) / FMath::Max(8.0, 2.0 * (LookM - 6.0));
                if (ReqDecel > CooldownComfortDecelMps2 * 1.15)
                {
                    EmergencyBrakeDemand = FMath::Max(EmergencyBrakeDemand,
                        FMath::Clamp(ReqDecel / FMath::Max(6.0, In.EffectiveBrakeDecelMps2), 0.0, CooldownEmergencyBrakeCap));
                }
            }
            (void)TrackLenCm;
        }
    }

    // 2. Gentle collision-free cruise spacing against nearby cars (lateral + longitudinal headway).
    double TargetSpeedMps = SafeCornerSpeedMps;
    double AvoidLatM = 0.0;
    if (In.NearbyCars && In.NumNearbyCars > 1 && In.Route && In.Route->Length > 100.0)
    {
        const double TrackLenM = In.Route->Length * 0.01;
        const double MaxSafeLatM = FMath::Max(0.5, In.TrackHalfWidthM - In.CarHalfWidthM - 0.80);
        for (int32 J = 0; J < In.NumNearbyCars; ++J)
        {
            const FCarKinematicInput& Other = In.NearbyCars[J];
            if (Other.CarIndex == In.EgoCarIndex) continue;
            const double Ds = FTourAISpatialField::WrapStationDeltaM(In.EgoStationM, Other.StationM, TrackLenM);
            if (Ds < -10.0 || Ds > 48.0) continue;
            const double CombW = In.CarHalfWidthM + Other.HalfWidthM;
            const double Dlat = Other.LateralM - In.EgoLateralM;
            if (FMath::Abs(Dlat) < CombW + 1.60)
            {
                const double PushSign = (Dlat >= 0.0) ? -1.0 : +1.0;
                const double Prox = FMath::Clamp(1.0 - FMath::Abs(Ds) / 40.0, 0.0, 1.0);
                AvoidLatM = FMath::Clamp(AvoidLatM + PushSign * 2.2 * Prox, -MaxSafeLatM, MaxSafeLatM);
                if (Ds > 0.0 && FMath::Abs(Dlat) < CombW + 0.85)
                {
                    const double CombLen = CombinedLongitudinalExtentM(2.3, 2.1, Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), Ds);
                    const double BumperGapM = FMath::Max(0.0, Ds - CombLen);
                    const double SafeFollowV = FMath::Sqrt(Other.SpeedMps * Other.SpeedMps
                        + 2.0 * SafeEmergDecel * FMath::Max(0.0, BumperGapM - 8.0));
                    TargetSpeedMps = FMath::Min(TargetSpeedMps, FMath::Max(0.0, SafeFollowV));
                    if (BumperGapM < 28.0 && V > Other.SpeedMps + 1.5)
                    {
                        const double ReqCarDecel = (V * V - Other.SpeedMps * Other.SpeedMps) / FMath::Max(4.0, 2.0 * FMath::Max(1.0, BumperGapM - 4.0));
                        if (ReqCarDecel > CooldownComfortDecelMps2)
                        {
                            EmergencyBrakeDemand = FMath::Max(EmergencyBrakeDemand,
                                FMath::Clamp(ReqCarDecel / FMath::Max(6.0, In.EffectiveBrakeDecelMps2), 0.0, CooldownEmergencyBrakeCap));
                        }
                    }
                }
            }
        }
    }

    // 3. Smooth throttle & braking command:
    //    - Normal cruise deceleration stays gentle (<= 0.25 g, brake <= 0.24f)
    //    - Emergency corner / traffic safety brake lifts cap up to 0.55f so 270+ kph T1 crossings never overshoot!
    const double ErrKph = (TargetSpeedMps - V) * 3.6;
    const float NormalThrottle = FMath::Clamp(float(ErrKph * 0.025), 0.0f, float(CooldownMaxThrottle));
    const float NormalBrake = FMath::Clamp(float((-ErrKph - 8.0) * 0.012), 0.0f, float(CooldownNormalBrakeCap));
    const float FinalBrake = FMath::Clamp(FMath::Max(NormalBrake, float(EmergencyBrakeDemand)), 0.0f, float(CooldownEmergencyBrakeCap));
    const float FinalThrottle = (FinalBrake > 0.01f) ? 0.0f : NormalThrottle;

    Out.TargetSpeedKph = TargetSpeedMps * 3.6;
    Out.SafeCornerSpeedKph = SafeCornerSpeedMps * 3.6;
    Out.AvoidLateralM = AvoidLatM;
    Out.Throttle = FinalThrottle;
    Out.Brake = FinalBrake;
    Out.bEmergencyCornerBraking = (EmergencyBrakeDemand > CooldownNormalBrakeCap + 0.02);
    return Out;
}
}
