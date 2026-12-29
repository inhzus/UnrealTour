#include "TourAILongitudinalArbitrator.h"
#include "TourAILateralSafety.h"
#include "TourAISpatialField.h"
#include "TourAITrajectorySolver.h"
#include "../TourRacingDriver.h"

namespace TourAI
{
namespace LongDetail
{
    struct FActuatorConfig
    {
        double SpeedScaleHalfSpan;
        double MistakeExitMaxM;
        double AnticMinM;
        double AnticMaxM;
        double AttackAnticScale;
        double AccelPlanMinMps2;
        double AccelPlanMaxMps2;
        double DraftLookNearCm;
        double DraftLookFarCm;
        double DraftAheadTolMps;
        double DraftNearTolMps;
        double DraftFarTolMps;
        double DraftCurvMaxInvM;
        double RecoverySlope;
        double RecoveryCap;
        double WashoutSlope;
        double WashoutCap;
        double WashoutBrakeSlope;
        double WashoutBrakeCap;
        double SevereCrossNonHighM;
        double SevereOutwardNonHighM;
        double SevereCrossHighM;
        double UndersteerExcessMinRad;
        double UndersteerOutwardMinM;
        double UndersteerSlopeRad;
        double UndersteerOutwardSlope;
        double UndersteerTrimCap;
        double UndersteerRiseHz;
        double UndersteerFallHz;
        double MaxTrimWashout;
        double MaxTrimNormal;
        double CbfSpeedFloor;
        double AttackLatCapHigh;
        double AttackLatCapOther;
        double AttackBrkCapHigh;
        double AttackBrkCapOther;
        double AttackLatScale;
        double AttackBrkScale;
        double OffLineAttackScale;
        double JerkBaseG;
        double JerkEmergG;
        double JerkFreeG;
        double JerkFollowStraightLo;
        double JerkFollowStraightHiG;
        double JerkFollowCornerDrop;
        double JerkFollowCornerRise;
        double JerkFollowCornerHi;
        double RespShiftHz;
        double RespNominalHz;
        double RespEmergHz;
        double RespHardBrakeHz;
        double RespFollowCornerLoHz;
        double RespFollowCornerHiHz;
        double RespFollowStrLoHz;
        double RespFollowStrHiHz;
        double PeakLatUseScale;
        double PeakLatUseFloor;
        double PeakLatClampLo;
        double GNormLo;
        double GNormHi;
        double RearStabSpanRad;
        double SideAccelClampMps2;
        double LatFiltHz;
        double ScrubMaxRad;
        double ScrubRearGain;
        double ScrubBrakeScale;
        double ScrubBrakeLo;
        double ScrubBrakeHi;
        double IceMaintMinSpeedMps;
        double IceMaintFullSpeedMps;
        double IceMaintSpeedSpanMps;
        double IceMaintMaxCurvInvM;
        double IceMaintRLatLo;
        double IceMaintRLatHi;
        double IceMaintDragLoN;
        double IceMaintDragHiN;
        double IceCoastLoN;
        double IceCoastHiN;
        double IceCoastMinSpeedMps;
        double IceCoastSpanMps;
        double UltraCoastN;
        double BrakeHysBrakingN;
        double BrakeHysCornerN;
        double BrakeHysStraightN;
        double BrakeCapFloorN;
        double EarlyShedSlope;
        double SkillRescueGain;
        double SkillRescueMin;
        double OverspeedRescueOffMps;
        double OverspeedRescueSpanMps;
        double SevereOverspeedOffMps;
        double SevereOverspeedSpanMps;
        double EmergTrailFloorMin;
        double RearBrakePadRad;
        double RearBrakeSpanRad;
        double RearBrakeMinScale;
        double FrontBrakeSlipScale;
        double FrontBrakeMinScale;
        double ShiftBrakeHoldBlend;
        double HighLatBlendLo;
        double HighLatBlendSpan;
        double ExitShareRLatScale;
        double AttackExitFlashMaxC;
        double AttackExitGripCap;
        double AttackExitGripScale;
        double SurplusSpan;
        double TractionFloor;
        double RearFlashHeatLoC;
        double RearFlashHeatHiC;
        double SlipStartBasePadRad;
        double SlipStartHeatPadRad;
        double FrontPushOutwardMinM;
        double FrontPushUndersteerMinRad;
        double MistakeThrottleMin;
        double HumanExitThrottleMin;
        double PedalUnderGoalMarginMps;
        double CoastDwellAccelMps2;
        double CoastDwellTimeS;
        double CornerBrakeMinRate;
        double CornerBrakeMaxRate;
        double HeavyBrakeBoostHi;
        double TrailBrakeRLatMin;
        // Semantically typed longitudinal & cooldown constants (RC-5 de-aliasing)
        double MinEffectiveBrakeDecelMps2;
        double MinYellowFlagBrakeDecelMps2;
        double FallbackYellowFlagBrakeDecelMps2;
        double CornerEntryCurvStartInvM;
        double LateBrakeAccelFullMps2;
        double MinActiveDraftThresh;
        double MinDirtyAirLossThresh;
        double RedlineValidMinMps;
        double CurvedAeroMinDraft;
        double BrakeEvalMinSpeedMps;
        double CapReleaseTolMps;
        double EmergFollowOverspeedMps;
        double FollowSlewLeadBrakeLoMps2;
        double FollowSlewLeadBrakeHiMps2;
        double FollowSlewOverspeedHiMps;
        double OffLineAccelHoldTolMps;
        double FollowAccelGapGainPerS2;
        double FollowAccelGapClampM;
        double FollowAccelMaxBrakeMps2;
        double FollowActiveMinLaneW;
        double FollowUrgencyLeadBrakeLoMps2;
        double FollowUrgencyCmdBrakeLoMps2;
        double HardBrakeRespThreshMps2;
        double MaxSideAccelDtS;
        double IceMaintOverspeedTolMps;
        double PlanBrakeFullAccelMps2;
        double CmdBrakeLoAccelMps2;
        double FollowRescueDecelLoMps2;
        double CollisionUrgencyBrakeLoMps2;
        double EmergTrailRLatStart;
        double EmergTrailRLatSpan;
        double FrontBrakeReliefMinSpeedMps;
        double FrontBrakeReliefSlipSpanFrac;
        double ShiftBrakeHoldMinPrevBrake;
        double PedalBoostMinAccelPlanMps2;
        double PedalBoostMinRawPedal;
        double GravelEscapeThrottleFloor;
        double BrakeActiveThresh;
        double HeavyBrakeOnsetMinBrake;
        double HeavyBrakeOnsetDecelMps2;
        double ThrottleActiveThresh;
        double ThrottleOffZeroSnap;
        double BrakeRippleMaxDelta;
        double CornerBrakeFullTargetRef;
        double CornerBrakeFreeAirRate;
        double HeavyBrakeBoostLoMps2;
        double SteadyBrakeResetThresh;
        double CooldownMinCruiseSpeedMps;
        double CooldownEmergDecelScale;
        double CooldownMinEmergDecelMps2;
        double CooldownOverspeedMarginMps;
        double CooldownReqDecelMinDenomM;
        double CooldownBrakeLookPadM;
        double CooldownMinBrakeDecelFloorMps2;
        double CooldownFallbackLatAccelMps2;
        double CooldownFallbackMinLookM;
        double CooldownRearScanDistM;
        double CooldownAvoidLatPushM;
        double CooldownFollowGapBufferM;
        double CooldownCarDecelMinDenomM;
        double CooldownCarDecelGapPadM;
        double CooldownNormalBrakeDeadbandKph;
        double CooldownEmergFlagMargin;
    };

    inline constexpr FActuatorConfig ActCfg = {
        .SpeedScaleHalfSpan        = 50.0,
        .MistakeExitMaxM           = 4.2,
        .AnticMinM                 = 1.2,
        .AnticMaxM                 = 10.0,
        .AttackAnticScale          = 0.90,
        .AccelPlanMinMps2          = -25.0,
        .AccelPlanMaxMps2          = 20.0,
        .DraftLookNearCm           = 5500.0,
        .DraftLookFarCm            = 11500.0,
        .DraftAheadTolMps          = 0.35,
        .DraftNearTolMps           = 0.75,
        .DraftFarTolMps            = 1.25,
        .DraftCurvMaxInvM          = 0.0025,
        .RecoverySlope             = 0.075,
        .RecoveryCap               = 0.12,
        .WashoutSlope              = 0.16,
        .WashoutCap                = 0.30,
        .WashoutBrakeSlope         = 0.48,
        .WashoutBrakeCap           = 0.78,
        .SevereCrossNonHighM       = 2.40,
        .SevereOutwardNonHighM     = 1.15,
        .SevereCrossHighM          = 3.50,
        .UndersteerExcessMinRad    = 0.022,
        .UndersteerOutwardMinM     = 1.45,
        .UndersteerSlopeRad        = 0.90,
        .UndersteerOutwardSlope    = 0.045,
        .UndersteerTrimCap         = 0.06,
        .UndersteerRiseHz          = 4.0,
        .UndersteerFallHz          = 3.5,
        .MaxTrimWashout            = 0.35,
        .MaxTrimNormal             = 0.20,
        .CbfSpeedFloor             = 0.76,
        .AttackLatCapHigh          = 0.935,
        .AttackLatCapOther         = 0.900,
        .AttackBrkCapHigh          = 0.968,
        .AttackBrkCapOther         = 0.955,
        .AttackLatScale            = 1.008,
        .AttackBrkScale            = 1.032,
        .OffLineAttackScale        = 1.045,
        .JerkBaseG                 = 11.5,
        .JerkEmergG                = 18.0,
        .JerkFreeG                 = 12.0,
        .JerkFollowStraightLo      = 65.0,
        .JerkFollowStraightHiG     = 15.0,
        .JerkFollowCornerDrop      = 38.0,
        .JerkFollowCornerRise      = 48.0,
        .JerkFollowCornerHi        = 105.0,
        .RespShiftHz               = 8.0,
        .RespNominalHz             = 18.0,
        .RespEmergHz               = 30.0,
        .RespHardBrakeHz           = 45.0,
        .RespFollowCornerLoHz      = 12.0,
        .RespFollowCornerHiHz      = 26.0,
        .RespFollowStrLoHz         = 16.0,
        .RespFollowStrHiHz         = 40.0,
        .PeakLatUseScale           = 1.04,
        .PeakLatUseFloor           = 0.95,
        .PeakLatClampLo            = 0.72,
        .GNormLo                   = 0.45,
        .GNormHi                   = 1.85,
        .RearStabSpanRad           = 0.045,
        .SideAccelClampMps2        = 35.0,
        .LatFiltHz                 = 12.0,
        .ScrubMaxRad               = 0.14,
        .ScrubRearGain             = 0.45,
        .ScrubBrakeScale           = 0.65,
        .ScrubBrakeLo              = 2.5,
        .ScrubBrakeHi              = 6.0,
        .IceMaintMinSpeedMps       = 26.0,
        .IceMaintFullSpeedMps      = 32.0,
        .IceMaintSpeedSpanMps      = 34.0,
        .IceMaintMaxCurvInvM       = 0.022,
        .IceMaintRLatLo            = 0.35,
        .IceMaintRLatHi            = 0.72,
        .IceMaintDragLoN           = 540.0,
        .IceMaintDragHiN           = 420.0,
        .IceCoastLoN               = 1050.0,
        .IceCoastHiN               = 600.0,
        .IceCoastMinSpeedMps       = 20.0,
        .IceCoastSpanMps           = 55.0,
        .UltraCoastN               = 260.0,
        .BrakeHysBrakingN          = 80.0,
        .BrakeHysCornerN           = 320.0,
        .BrakeHysStraightN         = 220.0,
        .BrakeCapFloorN            = 1000.0,
        .EarlyShedSlope            = 1.12,
        .SkillRescueGain           = 1.18,
        .SkillRescueMin            = 0.22,
        .OverspeedRescueOffMps     = 0.65,
        .OverspeedRescueSpanMps    = 1.60,
        .SevereOverspeedOffMps     = 2.40,
        .SevereOverspeedSpanMps    = 1.80,
        .EmergTrailFloorMin        = 0.70,
        .RearBrakePadRad           = 0.055,
        .RearBrakeSpanRad          = 0.06,
        .RearBrakeMinScale         = 0.35,
        .FrontBrakeSlipScale       = 1.45,
        .FrontBrakeMinScale        = 0.55,
        .ShiftBrakeHoldBlend       = 0.65,
        .HighLatBlendLo            = 0.68,
        .HighLatBlendSpan          = 0.32,
        .ExitShareRLatScale        = 0.92,
        .AttackExitFlashMaxC       = 122.0,
        .AttackExitGripCap         = 0.985,
        .AttackExitGripScale       = 1.03,
        .SurplusSpan               = 0.45,
        .TractionFloor             = 0.40,
        .RearFlashHeatLoC          = 122.0,
        .RearFlashHeatHiC          = 152.0,
        .SlipStartBasePadRad       = 0.008,
        .SlipStartHeatPadRad       = 0.018,
        .FrontPushOutwardMinM      = 0.95,
        .FrontPushUndersteerMinRad = 0.012,
        .MistakeThrottleMin        = 0.58,
        .HumanExitThrottleMin      = 0.85,
        .PedalUnderGoalMarginMps   = 0.6,
        .CoastDwellAccelMps2       = -3.5,
        .CoastDwellTimeS           = 0.06,
        .CornerBrakeMinRate        = 3.2,
        .CornerBrakeMaxRate        = 7.2,
        .HeavyBrakeBoostHi         = 11.0,
        .TrailBrakeRLatMin         = 0.12,
        .MinEffectiveBrakeDecelMps2 = 5.0,
        .MinYellowFlagBrakeDecelMps2 = 6.0,
        .FallbackYellowFlagBrakeDecelMps2 = 14.0,
        .CornerEntryCurvStartInvM  = 0.0020,
        .LateBrakeAccelFullMps2    = 4.5,
        .MinActiveDraftThresh      = 0.05,
        .MinDirtyAirLossThresh     = 0.02,
        .RedlineValidMinMps        = 10.0,
        .CurvedAeroMinDraft        = 0.15,
        .BrakeEvalMinSpeedMps      = 15.0,
        .CapReleaseTolMps          = 0.05,
        .EmergFollowOverspeedMps   = 3.5,
        .FollowSlewLeadBrakeLoMps2 = 3.5,
        .FollowSlewLeadBrakeHiMps2 = 10.0,
        .FollowSlewOverspeedHiMps  = 6.0,
        .OffLineAccelHoldTolMps    = 1.5,
        .FollowAccelGapGainPerS2   = 0.45,
        .FollowAccelGapClampM      = 4.0,
        .FollowAccelMaxBrakeMps2   = 18.0,
        .FollowActiveMinLaneW      = 0.15,
        .FollowUrgencyLeadBrakeLoMps2 = 3.5,
        .FollowUrgencyCmdBrakeLoMps2 = 4.0,
        .HardBrakeRespThreshMps2   = 4.0,
        .MaxSideAccelDtS           = 0.15,
        .IceMaintOverspeedTolMps   = 0.20,
        .PlanBrakeFullAccelMps2    = 2.4,
        .CmdBrakeLoAccelMps2       = 2.2,
        .FollowRescueDecelLoMps2   = 3.5,
        .CollisionUrgencyBrakeLoMps2 = 8.0,
        .EmergTrailRLatStart       = 0.45,
        .EmergTrailRLatSpan        = 0.45,
        .FrontBrakeReliefMinSpeedMps = 12.0,
        .FrontBrakeReliefSlipSpanFrac = 0.45,
        .ShiftBrakeHoldMinPrevBrake = 0.05,
        .PedalBoostMinAccelPlanMps2 = -0.05,
        .PedalBoostMinRawPedal     = 0.35,
        .GravelEscapeThrottleFloor = 0.35,
        .BrakeActiveThresh         = 0.05,
        .HeavyBrakeOnsetMinBrake   = 0.30,
        .HeavyBrakeOnsetDecelMps2  = 6.0,
        .ThrottleActiveThresh      = 0.05,
        .ThrottleOffZeroSnap       = 0.02,
        .BrakeRippleMaxDelta       = 0.12,
        .CornerBrakeFullTargetRef  = 0.55,
        .CornerBrakeFreeAirRate    = 10.0,
        .HeavyBrakeBoostLoMps2     = 6.0,
        .SteadyBrakeResetThresh    = 0.35,
        .CooldownMinCruiseSpeedMps = 10.0,
        .CooldownEmergDecelScale   = 0.55,
        .CooldownMinEmergDecelMps2 = 5.0,
        .CooldownOverspeedMarginMps = 1.5,
        .CooldownReqDecelMinDenomM = 8.0,
        .CooldownBrakeLookPadM     = 6.0,
        .CooldownMinBrakeDecelFloorMps2 = 6.0,
        .CooldownFallbackLatAccelMps2 = 7.2,
        .CooldownFallbackMinLookM  = 5.0,
        .CooldownRearScanDistM     = 10.0,
        .CooldownAvoidLatPushM     = 2.2,
        .CooldownFollowGapBufferM  = 8.0,
        .CooldownCarDecelMinDenomM = 4.0,
        .CooldownCarDecelGapPadM   = 4.0,
        .CooldownNormalBrakeDeadbandKph = 8.0,
        .CooldownEmergFlagMargin   = 0.02
    };
}

double FTourAILongitudinalArbitrator::ComputeYellowFlagStopDistM(double SpeedMps, double EffectiveBrakeDecelMps2)
{
    const FLongitudinalConfig& C = LongitudinalCal::Cfg;
    const double V = FMath::Max(0.0, SpeedMps);
    const double SafeDecel = FMath::Max(LongDetail::ActCfg.MinEffectiveBrakeDecelMps2, EffectiveBrakeDecelMps2);
    return (V * V) / (2.0 * SafeDecel) + C.YellowFlagReactionTimeS * V + C.YellowFlagStopPadM;
}

double FTourAILongitudinalArbitrator::ComputeYellowFlagSpeedCapMps(
    double BumperGapM, double EgoSpeedMps, double ObstacleSpeedMps, double EffectiveBrakeDecelMps2)
{
    const FLongitudinalConfig& C = LongitudinalCal::Cfg;
    const double SafeDecel = FMath::Max(LongDetail::ActCfg.MinEffectiveBrakeDecelMps2, EffectiveBrakeDecelMps2);
    const double ObsV = FMath::Max(0.0, ObstacleSpeedMps);
    const double AvailStopM = FMath::Max(0.0, BumperGapM - C.YellowFlagStopPadM - C.YellowFlagReactionTimeS * FMath::Max(0.0, EgoSpeedMps));
    return FMath::Sqrt(ObsV * ObsV + 2.0 * SafeDecel * AvailStopM);
}

FLongitudinalArbitratorOutput FTourAILongitudinalArbitrator::Evaluate(
    const FLongitudinalArbitratorInput& In,
    FLongitudinalArbitratorState& State)
{
    const FLongitudinalConfig& C = LongitudinalCal::Cfg;
    const LongDetail::FActuatorConfig& A = LongDetail::ActCfg;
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
    const double AccelLocal = A.SpeedScaleHalfSpan * (FMath::Square(Speed[J]) - FMath::Square(Speed[I])) / FMath::Max(1.0, DsCm);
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
        && (!In.EffectiveThermal.bValid || FMath::Max(In.EffectiveThermal.FrontMaxFlashC, In.EffectiveThermal.RearMaxFlashC) < C.RearFlashOnsetC - 2.0);

    const double VPlanNominal = VPlan;
    // Committed late-braking onset shift (strictly on straight approach, fades to 0 by turn-in
    // AND fades smoothly when already carrying slipstream overspeed V > VPlan so kinetic energy is respected!).
    if (bAttackPushActive && AccelLocal < PhysConst.HardBrakeAccelMps2 && LocalCurv < PhysConst.CurvCornerInvM)
    {
        const double OverspeedFade = 1.0 - SmoothStepRange(0.5, 2.5, V - VPlanNominal);
        const double LateBrakeW = (1.0 - SmoothStepRange(A.CornerEntryCurvStartInvM, PhysConst.CurvCornerInvM, LocalCurv))
            * SmoothStepRange(-PhysConst.HardBrakeAccelMps2, A.LateBrakeAccelFullMps2, -AccelLocal) * OverspeedFade;
        const double LateShiftM = C.LateBrakeMaxShiftM * LateBrakeW;
        if (LateShiftM > PhysConst.Quarter)
        {
            const double BackAlongCm = FMath::Fmod(FMath::Fmod(In.Here.Along - LateShiftM * 100.0, Line.Length) + Line.Length, Line.Length);
            const int32 BackEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, BackAlongCm) - 1, 0, N - 1);
            const int32 BackNext = (BackEdge + 1) % N;
            const double BackFrac = (BackAlongCm - Line.Stations[BackEdge]) / FMath::Max(1.0, Line.Stations[BackEdge + 1] - Line.Stations[BackEdge]);
            const double VBack = FMath::Lerp(Speed[BackEdge], Speed[BackNext], BackFrac);
            if (VBack > VPlan)
            {
                VPlan = FMath::Min(VBack, VPlan * C.LateBrakeMaxScale);
            }
        }
    }

    const double AttackAnticipationScale = bAttackPushActive ? A.AttackAnticScale : 1.0;
    const double MistakeBrakeTrimM = FMath::Clamp(ActiveRacecraft.MistakeBrakeDelayM, 0.0, A.MistakeExitMaxM) * PressureMistakeBrakeDelayScale;
    const double AnticipationM = FMath::Clamp(V * Profile.BrakeAnticipationS * AttackAnticipationScale - MistakeBrakeTrimM, A.AnticMinM, A.AnticMaxM);
    const double AheadAlongCm = FMath::Fmod(In.Here.Along + AnticipationM * 100.0, Line.Length);
    const int32 AheadEdge = FMath::Clamp(Algo::UpperBound(Line.Stations, AheadAlongCm) - 1, 0, N - 1);
    const int32 AheadNext = (AheadEdge + 1) % N;
    const double AheadFrac = (AheadAlongCm - Line.Stations[AheadEdge]) / FMath::Max(1.0, Line.Stations[AheadEdge + 1] - Line.Stations[AheadEdge]);
    const double VAhead = FMath::Lerp(Speed[AheadEdge], Speed[AheadNext], AheadFrac);
    const double AccelAhead = (VAhead * VAhead - VPlanNominal * VPlanNominal) / (2.0 * AnticipationM);
    double AccelPlan = FMath::Clamp((VAhead < VPlanNominal) ? FMath::Min(AccelLocal, AccelAhead) : AccelLocal, A.AccelPlanMinMps2, A.AccelPlanMaxMps2);

    const double VPlanRaw = VPlan;
    if ((LiveDraft > A.MinActiveDraftThresh || bAttackPushActive) && AccelPlan >= -PhysConst.Quarter && LocalCurv < A.DraftCurvMaxInvM && VAhead >= VPlan - A.DraftAheadTolMps)
    {
        const double Check55Cm = FMath::Fmod(In.Here.Along + A.DraftLookNearCm, Line.Length);
        const double Check115Cm = FMath::Fmod(In.Here.Along + A.DraftLookFarCm, Line.Length);
        const int32 Check55Edge = FMath::Clamp(Algo::UpperBound(Line.Stations, Check55Cm) - 1, 0, N - 1);
        const int32 Check115Edge = FMath::Clamp(Algo::UpperBound(Line.Stations, Check115Cm) - 1, 0, N - 1);
        if (Speed[Check55Edge] >= VPlan - A.DraftNearTolMps && Speed[Check115Edge] >= VPlan - A.DraftFarTolMps)
        {
            const double TowBoostMps = FMath::Max(LiveDraft * C.TowBoostDraftGainMps, bAttackPushActive ? C.TowBoostAttackFloorMps : 0.0);
            const double MaxPhysV = (Car.RedlineMps > A.RedlineValidMinMps) ? (Car.RedlineMps - 0.5) : (VPlan + TowBoostMps);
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
    if (HumanVar.EarlyBrakeShiftM > PhysConst.Quarter && Line.Length > 100.0)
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

    // Wave 2B: Unified SSOT wet & NASA TN D-2056 hydroplaning grip scale (strictly 1.0 when dry!).
    const bool bWetFieldActive = (In.WetnessField != nullptr && In.WetnessField->IsWetActive());
    const double NomWheelLoadN = FMath::Max(500.0, Car.LoadRefN > 100.0 ? Car.LoadRefN : (0.25 * Car.Mass * 9.81));
    const double LegacyWetHydroScale = (!bWetFieldActive && Car.bWetMode && Car.Wetness > 1.e-4)
        ? WetGripCal::ComputeHydroplaneGripScale(
            V, WetGripCal::LegacyStandingWaterProxyMm * FMath::Clamp(Car.Wetness, 0.0, 1.0),
            Car.WetDrainSpec.NominalPressureKPa, NomWheelLoadN, NomWheelLoadN, Car.WetDrainSpec)
        : 1.0;
    const double HydroGripScale = (bWetFieldActive || In.LocalHydroScale < 0.999)
        ? FMath::Clamp(In.LocalHydroScale, 0.18, 1.0)
        : LegacyWetHydroScale;
    const double WetMuRatioLocal = FMath::Clamp(In.LocalWetMuRatio, 0.20, 1.20);
    const double CombinedWetGripScale = FMath::Clamp(WetMuRatioLocal * HydroGripScale, 0.14, 1.20);
    const bool bWetAttenuated = (CombinedWetGripScale < 0.999);
    const double WetCornerScale = (bWetAttenuated && LocalCurv > A.CornerEntryCurvStartInvM)
        ? FMath::Lerp(1.0, FMath::Sqrt(CombinedWetGripScale), SmoothStepRange(A.CornerEntryCurvStartInvM, 0.0065, LocalCurv))
        : 1.0;
    const double WetSlipEnvelopeScale = bWetAttenuated
        ? FMath::Clamp(FMath::Sqrt(CombinedWetGripScale), WetGripCal::WetSlipEnvelopeMinScale, 1.0)
        : 1.0;

    // P1-02 / P1-03: Gentle -8% courtesy speed lift when actively yielding under BlueFlagYield.
    const double BlueFlagScale = (ActiveRacecraft.DriverMode == EAIDriverMode::BlueFlagYield)
        ? FMath::Clamp(ActiveRacecraft.BlueFlagSpeedScale, 0.80, 1.0) : 1.0;

    // =========================================================================
    // CONSTRAINT 1: v_grip_ellipse — Single Friction-Circle Corner Speed Bound
    // (Single dirty-air deduction via FAIVehicleCapabilityView; no Layer 4 duplicate,
    //  no Layer 5 duplicate EdgeOvershoot/Washout, no anonymous GentleOffsetTrim!)
    // =========================================================================
    const double RecoveryErrM = (FMath::Abs(In.AppliedOffsetM) > PhysConst.Quarter) ? 0.0 : FMath::Abs(In.CrossTrackM);
    const double SevereWashoutM = (Profile.Tier != TourDrive::EAIDifficulty::High && FMath::Abs(In.CurrentLateralOffsetM) < PhysConst.Quarter)
        ? FMath::Max(FMath::Max(0.0, FMath::Abs(In.CrossTrackM) - A.SevereCrossNonHighM), FMath::Max(0.0, In.OutwardErrM - A.SevereOutwardNonHighM))
        : ((FMath::Abs(In.CurrentLateralOffsetM) < PhysConst.Quarter) ? FMath::Max(0.0, FMath::Abs(In.CrossTrackM) - A.SevereCrossHighM) : 0.0);
    const double Recovery = FMath::Clamp((RecoveryErrM - Profile.RecoveryStartM) * A.RecoverySlope, 0.0, A.RecoveryCap)
        + FMath::Clamp(SevereWashoutM * A.WashoutSlope, 0.0, A.WashoutCap);
    const double WashoutBrakeFloor = FMath::Clamp(SevereWashoutM * A.WashoutBrakeSlope, 0.0, A.WashoutBrakeCap);
    const double RawUndersteerTrim = (In.FrontUndersteerExcessRad > A.UndersteerExcessMinRad && In.OutwardErrM > A.UndersteerOutwardMinM)
        ? FMath::Clamp((In.FrontUndersteerExcessRad - A.UndersteerExcessMinRad) * A.UndersteerSlopeRad + (In.OutwardErrM - A.UndersteerOutwardMinM) * A.UndersteerOutwardSlope, 0.0, A.UndersteerTrimCap)
        : 0.0;
    State.SmoothedUndersteerTrim = FMath::FInterpTo(State.SmoothedUndersteerTrim, RawUndersteerTrim, SafeDt,
        RawUndersteerTrim > State.SmoothedUndersteerTrim ? A.UndersteerRiseHz : A.UndersteerFallHz);
    const double MaxCombinedTrim = (SevereWashoutM > 0.0) ? A.MaxTrimWashout : A.MaxTrimNormal;
    const double CombinedTrim = FMath::Min(MaxCombinedTrim, (1.0 - In.Confidence) + Recovery + State.SmoothedUndersteerTrim);

    const double LocalVertK = bHasPlanSamples
        ? FMath::Lerp(SharedPlan.Samples[I].VerticalCurvInvM, SharedPlan.Samples[J].VerticalCurvInvM, Fraction) : 0.0;
    const double SingleDirtyAirCornerScale = TourDrive::FRacingDriver::ComputeDirtyAirCornerSpeedScale(
        LiveDraft, V, LocalCurv, LocalVertK);
    const double DebrisScale = (In.ActiveMaxTireDebris > TourDrive::AiSurfaceActiveThreshold && LocalCurv > A.CornerEntryCurvStartInvM)
        ? (1.0 - TourDrive::AiDirtyTireCornerSpeedMargin * In.ActiveMaxTireDebris) : 1.0;
    const double CbfSpeedScale = (In.CbfThrottleScale < 0.99) ? FMath::Lerp(A.CbfSpeedFloor, 1.0, In.CbfThrottleScale) : 1.0;

    const double VGripEllipse = VPlan * (1.0 - CombinedTrim) * SingleDirtyAirCornerScale * DebrisScale * CbfSpeedScale * WetCornerScale * BlueFlagScale;
    Out.VGripEllipseMps = VGripEllipse;

    // =========================================================================
    // CONSTRAINT 2: v_brake_kinematic — Unified Forward Braking + Displaced-Arc Envelope
    // (Merges legacy SlipstreamBrakeCal 8-point LUT + SolveDisplacedArcBraking into ONE!)
    // =========================================================================
    double VBrakeKinematic = VPlan;
    const double DirtyAirLoss = 1.0 - DirtyAirDownforceScale;
    const bool bCommittedOutOfWake = bAttackPushActive && (LiveDraft < C.CommittedWakeExemptDraft);
    const bool bSlipstreamOverspeedNow = (LiveDraft > A.MinActiveDraftThresh || DirtyAirLoss > A.MinDirtyAirLossThresh) && (V > VPlanRaw + 0.8);
    const bool bDirtyAirCornerLookNow = (LiveDraft > 0.10) && (V > TourDrive::DirtyAirCornerBudgetCal::SpeedOnsetMps) && (V >= VPlanRaw - 0.50);
    const bool bCurvedHighAeroApproach = (V >= 46.0) && (LiveDraft >= A.CurvedAeroMinDraft) && (LocalCurv < 0.0075);
    const bool bApproachCurvOk = (LocalCurv < PhysConst.CurvGentleInvM) || bCurvedHighAeroApproach;

    if (ActiveRacecraft.bActive && !bCommittedOutOfWake && bApproachCurvOk && (bSlipstreamOverspeedNow || bDirtyAirCornerLookNow))
    {
        const double EffBrkDecelNow = FMath::Max(bWetAttenuated ? 3.0 : A.MinEffectiveBrakeDecelMps2,
            (Car.BrakeCapacityN(FMath::Max(A.BrakeEvalMinSpeedMps, V)) / FMath::Max(100.0, Car.Mass))
            * Profile.BrakeUse * C.BrakeMarginScale * DirtyAirDownforceScale * CombinedWetGripScale);
        const double AdaptiveLookHorizonM = ComputeAdaptiveBrakeLookaheadM(V, EffBrkDecelNow);
        const int32 AdaptiveLookSteps = MaxDisplacedArcSamples - 1;
        const double AdaptiveLookStepM = AdaptiveLookHorizonM / double(AdaptiveLookSteps);
        const double TireWidthM = 2.0 * FMath::Max(0.10, Car.TireTreadHalfM);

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

            const double VMidMps = FMath::Max(A.BrakeEvalMinSpeedMps, FMath::Sqrt(0.5 * (V * V + VTgtFut * VTgtFut)));
            double WetBrkScale = CombinedWetGripScale;
            if (bWetFieldActive)
            {
                const double FutPlanLat = bHasPlanSamples
                    ? FMath::Lerp(SharedPlan.Samples[FutEdge].LateralOffsetM, SharedPlan.Samples[FutNext].LateralOffsetM, FutFrac) : 0.0;
                const double FutHalfW = (In.CenterHalfWidthsM && In.CenterHalfWidthsM->IsValidIndex(FutEdge))
                    ? FMath::Lerp((*In.CenterHalfWidthsM)[FutEdge], (*In.CenterHalfWidthsM)[FutNext], FutFrac) : (Line.HalfWidth * 0.01);
                const FWheelTrackWetGripSample FutWet = WetGripCal::SampleWheelTracks(
                    *In.WetnessField, FutAlongCm * 0.01, FutPlanLat + In.AppliedOffsetM, Car.HalfTrackM, FutHalfW,
                    VMidMps, Car.DryMuBaseline, Car.WetMuBaseline, NomWheelLoadN, TireWidthM,
                    Car.WetDrainSpec, Car.bWetMode, -1.0, -1.0, /*bComputeWaterDrag=*/false);
                WetBrkScale = FMath::Clamp(FutWet.MuEffMean - 0.30 * FutWet.AbsSplitMu, 0.14, 1.15);
            }
            else if (Car.bWetMode && Car.Wetness > 1.e-4)
            {
                WetBrkScale = WetGripCal::ComputeHydroplaneGripScale(
                    VMidMps, WetGripCal::LegacyStandingWaterProxyMm * FMath::Clamp(Car.Wetness, 0.0, 1.0),
                    Car.WetDrainSpec.NominalPressureKPa, NomWheelLoadN, NomWheelLoadN, Car.WetDrainSpec);
            }
            const double SafeBrkDecel = FMath::Max(bWetAttenuated ? 3.0 : A.MinEffectiveBrakeDecelMps2,
                (Car.BrakeCapacityN(VMidMps) / FMath::Max(100.0, Car.Mass))
                * Profile.BrakeUse * C.BrakeMarginScale * DirtyAirDownforceScale * WetBrkScale);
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

    // Displaced-arc off-line & Wave 2B 31-point (s,d) puddle braking envelope (pure geometric curvature +
    // coupled friction ellipse; runs in BOTH free air and traffic whenever WetnessField->IsWetActive()!).
    double RawOffLineSpeedCap = 0.0;
    double OffLineSpeedCap = 0.0;
    bool bOffLineBrakeComp = false;
    const bool bAllowOffLineComp = bWetFieldActive || In.bCommandingOffLineCorridor || (FMath::Abs(In.CurrentLateralOffsetM) > PhysConst.Quarter);
    if (bAllowOffLineComp && bHasPlanSamples)
    {
        FTourAITrajectorySolver::FOffLineSolveInput SolveIn;
        SolveIn.Line = &Line;
        SolveIn.SharedPlan = &SharedPlan;
        SolveIn.CenterHalfWidthsM = (In.CenterHalfWidthsM && !In.CenterHalfWidthsM->IsEmpty()) ? In.CenterHalfWidthsM->GetData() : nullptr;
        SolveIn.NumHalfWidths = In.CenterHalfWidthsM ? In.CenterHalfWidthsM->Num() : 0;
        SolveIn.BrakeEnv = Car.BuildBrakeEnvelope();
        const double AttackLatCap = (Profile.Tier == TourDrive::EAIDifficulty::High) ? A.AttackLatCapHigh : A.AttackLatCapOther;
        const double AttackBrkCap = (Profile.Tier == TourDrive::EAIDifficulty::High) ? A.AttackBrkCapHigh : A.AttackBrkCapOther;
        SolveIn.LateralUse = bAttackPushActive ? FMath::Min(AttackLatCap, Profile.LateralUse * A.AttackLatScale) : Profile.LateralUse;
        SolveIn.BrakeUse = bAttackPushActive ? FMath::Min(AttackBrkCap, Profile.BrakeUse * A.AttackBrkScale) : Profile.BrakeUse;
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
        if (bWetFieldActive)
        {
            SolveIn.WetnessField = In.WetnessField;
            SolveIn.WetDrainSpec = Car.WetDrainSpec;
            SolveIn.DryMuBaseline = Car.DryMuBaseline;
            SolveIn.WetMuBaseline = Car.WetMuBaseline;
            SolveIn.HalfTrackM = Car.HalfTrackM;
            SolveIn.NominalWheelLoadN = NomWheelLoadN;
            SolveIn.TireWidthM = 2.0 * FMath::Max(0.10, Car.TireTreadHalfM);
            SolveIn.PerceivedWetness = In.PerceivedWetness;
            SolveIn.bPlanBakedWet = Car.bWetMode;
        }

        const FDisplacedArcResult ArcRes = FTourAITrajectorySolver::SolveDisplacedArcBraking(SolveIn);
        if (ArcRes.bActive && ArcRes.SpeedCapMps > 0.0)
        {
            RawOffLineSpeedCap = ArcRes.SpeedCapMps;
        }
    }

    const double OffLineRiseRateMps2 = (ActiveRacecraft.bActive && ActiveRacecraft.bSideBySide && ActiveRacecraft.bTwoWideExitRelease)
        ? C.OffLineRiseTwoWideExitMps2 : C.OffLineRiseNominalMps2;
    if (RawOffLineSpeedCap > 0.0 && RawOffLineSpeedCap < VPlan)
    {
        if (State.SmoothedOffLineCapMps <= 0.0)
            State.SmoothedOffLineCapMps = FMath::Max(V, VPlan);
        // WP5: Smooth mild wet/puddle speed-cap ripples on fast cruise/sweepers ONLY;
        // NEVER throttle downward slew during active corner braking zones!
        double EffDropSlewMps2 = C.OffLineDropSlewMps2;
        double EffRiseSlewMps2 = OffLineRiseRateMps2;
        constexpr struct FWetRippleSlewCal
        {
            double CruiseMinAccelMps2;
            double GentleDropMps2;
            double GentleRiseMps2;
            double UrgentOverspeedLoMps;
            double UrgentOverspeedHiMps;
        } WetSlew = { -1.0, 16.0, 10.0, 0.8, 2.8 };
        if (bWetFieldActive && AccelPlan >= WetSlew.CruiseMinAccelMps2 && LocalCurv <= PhysConst.CurvCornerInvM)
        {
            const double BrakeUrgencyW = SmoothStepRange(WetSlew.UrgentOverspeedLoMps, WetSlew.UrgentOverspeedHiMps, V - RawOffLineSpeedCap);
            EffDropSlewMps2 = FMath::Lerp(WetSlew.GentleDropMps2, C.OffLineDropSlewMps2, BrakeUrgencyW);
            EffRiseSlewMps2 = FMath::Min(OffLineRiseRateMps2, FMath::Lerp(WetSlew.GentleRiseMps2, OffLineRiseRateMps2, BrakeUrgencyW));
        }
        State.SmoothedOffLineCapMps += FMath::Clamp(
            RawOffLineSpeedCap - State.SmoothedOffLineCapMps, -EffDropSlewMps2 * SafeDt, EffRiseSlewMps2 * SafeDt);
        OffLineSpeedCap = State.SmoothedOffLineCapMps;
    }
    else if (State.SmoothedOffLineCapMps > 0.0)
    {
        State.SmoothedOffLineCapMps += OffLineRiseRateMps2 * SafeDt;
        if (State.SmoothedOffLineCapMps >= VPlan - A.CapReleaseTolMps) State.SmoothedOffLineCapMps = 0.0;
        else OffLineSpeedCap = State.SmoothedOffLineCapMps;
    }

    if (OffLineSpeedCap > 0.0 && OffLineSpeedCap < VPlan)
    {
        const double EffectiveOffCap = (bAttackPushActive && LocalCurv < PhysConst.CurvCornerInvM)
            ? FMath::Lerp(FMath::Min(VPlan, OffLineSpeedCap * 1.045), OffLineSpeedCap, SmoothStepRange(A.CornerEntryCurvStartInvM, PhysConst.CurvCornerInvM, LocalCurv))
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

    // CONSTRAINT 4: v_thermal_envelope
    const double ThermalGripScale = In.EffectiveThermal.bValid
        ? FMath::Clamp(0.5 * (In.EffectiveThermal.FrontGripScale + In.EffectiveThermal.RearGripScale), 0.76, 1.04) : 1.0;
    const double ThermalPaceScale = FMath::Clamp(ActiveRacecraft.ThermalPaceScale, 0.94, 1.005);
    const double ThermalConservatism = FMath::Clamp(ActiveRacecraft.ThermalGripConservatism, 0.91, 1.0);
    const double CornerThermalBlend = SmoothStepRange(A.CornerEntryCurvStartInvM, 0.0060, LocalCurv);
    const double EffectiveThermalPaceScale = FMath::Lerp(1.0, ThermalPaceScale, CornerThermalBlend);

    const double EffRearFlashOnsetC = (In.HotRearFlashOnsetC > 50.0) ? In.HotRearFlashOnsetC : C.RearFlashOnsetC;
    const double EffSevereFlashOnsetC = EffRearFlashOnsetC + (C.SevereFlashOnsetC - C.RearFlashOnsetC);
    const bool bRearFlashHot = In.EffectiveThermal.bValid && (In.EffectiveThermal.RearMaxFlashC > EffRearFlashOnsetC);
    double HotRearCornerScale = 1.0;
    if (bRearFlashHot && CornerThermalBlend > 1.e-4)
    {
        const double SevereExcessC = FMath::Max(0.0, In.EffectiveThermal.RearMaxFlashC - EffSevereFlashOnsetC);
        const double PhysRearScale = FMath::Sqrt(FMath::Clamp(In.EffectiveThermal.RearGripScale, 0.70, 1.0));
        const double FlashCurveScale = 1.0
            - C.HotRearGoalSlopePerC * (In.EffectiveThermal.RearMaxFlashC - EffRearFlashOnsetC)
            - C.SevereFlashGoalSlopePerC * SevereExcessC;
        HotRearCornerScale = FMath::Lerp(1.0,
            FMath::Clamp(FMath::Min(PhysRearScale, FlashCurveScale), C.HotRearGoalMinScale, 1.0),
            CornerThermalBlend);
    }
    const double VThermalEnvelope = VPlan * EffectiveThermalPaceScale * HotRearCornerScale;
    Out.VThermalEnvelopeMps = VThermalEnvelope;

    const double PlanGoalMps = FMath::Min3(VGripEllipse, VBrakeKinematic, VThermalEnvelope);

    // CONSTRAINT 3: v_gap_ttc
    const bool bContinuousFollowActive = ActiveRacecraft.bActive
        && ActiveRacecraft.bHasContinuousFollow
        && (ActiveRacecraft.FollowLaneWeight > 0.01);

    double RawRacecraftCap = (ActiveRacecraft.bActive && ActiveRacecraft.LongitudinalSpeedCapMps > 0.0)
        ? ActiveRacecraft.LongitudinalSpeedCapMps : 0.0;

    bool bYellowFlagEmergency = false;
    if (ActiveRacecraft.bActive && ActiveRacecraft.bYellowFlagBlocked && ActiveRacecraft.YellowFlagStopGapM < YellowFlagScanWindowM)
    {
        const double EffBrkDecel = In.Capability.bValid
            ? FMath::Max(A.MinYellowFlagBrakeDecelMps2, In.Capability.EffectiveBrakeDecelMps2 * C.BrakeMarginScale)
            : FMath::Max(A.MinYellowFlagBrakeDecelMps2, (Car.BrakeCapacityN(FMath::Max(A.BrakeEvalMinSpeedMps, V)) / FMath::Max(100.0, Car.Mass)) * Profile.BrakeUse * C.BrakeMarginScale);
        const double YellowCapMps = ComputeYellowFlagSpeedCapMps(
            ActiveRacecraft.YellowFlagStopGapM, V, ActiveRacecraft.YellowFlagObstacleSpeedMps, EffBrkDecel);
        const double StopDistM = ComputeYellowFlagStopDistM(V, EffBrkDecel);
        if (RawRacecraftCap <= 0.0 || YellowCapMps < RawRacecraftCap)
        {
            RawRacecraftCap = YellowCapMps;
        }
        if (ActiveRacecraft.YellowFlagStopGapM <= StopDistM + C.YellowFlagEmergencyPadM)
        {
            bYellowFlagEmergency = true;
        }
    }

    const double HardBufNow = FMath::Clamp(C.HardBufSpeedSlopeS * V, C.HardBufMinM, (V > 76.0) ? C.HardBufMaxHighSpeedM : C.HardBufMaxNormM);
    const bool bEmergencyFollowCap = bYellowFlagEmergency || (ActiveRacecraft.bActive
        && ActiveRacecraft.bHasLongitudinalLead
        && ((ActiveRacecraft.InlineTtcS < PhysConst.ThreeQuarter)
            || (ActiveRacecraft.InlineTtcS < 1.35 && ActiveRacecraft.FollowAccelCmdMps2 < -12.0
                && RawRacecraftCap > 0.0 && V > RawRacecraftCap + A.EmergFollowOverspeedMps)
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
                SmoothStepRange(A.FollowSlewLeadBrakeLoMps2, A.FollowSlewLeadBrakeHiMps2, -ActiveRacecraft.LeadAccelMps2),
                SmoothStepRange(2.0, A.FollowSlewOverspeedHiMps, V - RawRacecraftCap));
            const double MaxDrop = FMath::Lerp(C.FollowSlewMinMps2, C.FollowSlewMaxMps2, LeadBrakeSlewW) * SafeDt;
            State.SmoothedFollowCapMps += FMath::Clamp(RawRacecraftCap - State.SmoothedFollowCapMps, -MaxDrop, C.FollowReleaseSlewMps2 * SafeDt);
        }
        if (State.SmoothedFollowCapMps < PlanGoalMps)
        {
            VGapTtc = State.SmoothedFollowCapMps;
            AppliedRacecraftCap = State.SmoothedFollowCapMps;
        }
    }
    else if (State.SmoothedFollowCapMps > 0.0)
    {
        State.SmoothedFollowCapMps += C.FollowReleaseSlewMps2 * SafeDt;
        if (State.SmoothedFollowCapMps >= PlanGoalMps - A.CapReleaseTolMps)
            State.SmoothedFollowCapMps = 0.0;
        else
        {
            VGapTtc = State.SmoothedFollowCapMps;
            AppliedRacecraftCap = State.SmoothedFollowCapMps;
        }
    }

    const double Goal = FMath::Min(PlanGoalMps, VGapTtc);
    Out.VGapTtcMps = VGapTtc;
    Out.VGoalMps = Goal;
    Out.TargetKph = Goal * 3.6;
    Out.PlannedSpeedMps = FMath::Min(VPlan, VBrakeKinematic);
    Out.RacecraftSpeedCapMps = AppliedRacecraftCap;

    double EffectiveAccelPlan = AccelPlan;
    if (bOffLineBrakeComp && V >= OffLineSpeedCap - A.OffLineAccelHoldTolMps)
    {
        EffectiveAccelPlan = FMath::Min(EffectiveAccelPlan, 0.0);
    }

    const double RawPlanCmdAccelMps2 = EffectiveAccelPlan + C.SpeedFeedbackGainPerS * ((bContinuousFollowActive ? PlanGoalMps : Goal) - V);
    double RawCmdAccelMps2 = RawPlanCmdAccelMps2;
    if (bYellowFlagEmergency)
    {
        const double EffBrkDecel = In.Capability.bValid ? In.Capability.EffectiveBrakeDecelMps2 : A.FallbackYellowFlagBrakeDecelMps2;
        const double ReqDecel = FMath::Clamp(
            (ActiveRacecraft.YellowFlagObstacleSpeedMps * ActiveRacecraft.YellowFlagObstacleSpeedMps - V * V)
                / FMath::Max(2.0, 2.0 * FMath::Max(1.0, ActiveRacecraft.YellowFlagStopGapM - C.YellowFlagStopPadM)),
            -EffBrkDecel, 0.0);
        RawCmdAccelMps2 = FMath::Min(RawCmdAccelMps2, FMath::Min(ReqDecel, C.SpeedFeedbackGainPerS * (Goal - V)));
    }
    else if (bContinuousFollowActive)
    {
        const double LaneW = FMath::Clamp(ActiveRacecraft.FollowLaneWeight, 0.0, 1.0);
        double FollowCmd = FMath::Clamp(ActiveRacecraft.FollowAccelCmdMps2, -18.5, 12.0);
        if (bEmergencyFollowCap && AppliedRacecraftCap > 0.0)
        {
            FollowCmd = FMath::Min(FollowCmd, C.SpeedFeedbackGainPerS * (Goal - V));
        }
        const bool bSafeStraightSurplus = (LocalCurv < 0.0025)
            && (RawPlanCmdAccelMps2 >= 0.0)
            && (ActiveRacecraft.GapErrorM > 2.0)
            && (RawRacecraftCap <= 0.0 || V < RawRacecraftCap - A.OffLineAccelHoldTolMps)
            && !bEmergencyFollowCap;
        if (bSafeStraightSurplus && FollowCmd < 0.0) FollowCmd = 0.0;
        RawCmdAccelMps2 = FMath::Min(RawPlanCmdAccelMps2, FMath::Lerp(RawPlanCmdAccelMps2, FMath::Min(RawPlanCmdAccelMps2, FollowCmd), LaneW));
    }
    else if (AppliedRacecraftCap > 0.0)
    {
        const double RawFollowAccel = ActiveRacecraft.LeadAccelMps2 + A.FollowAccelGapGainPerS2 * FMath::Clamp(ActiveRacecraft.GapErrorM, -A.FollowAccelGapClampM, A.FollowAccelGapClampM);
        const double FollowAccelCeiling = ActiveRacecraft.bHasLongitudinalLead
            ? ((ActiveRacecraft.LeadAccelMps2 < -0.5) ? FMath::Clamp(RawFollowAccel, -A.FollowAccelMaxBrakeMps2, 0.0) : FMath::Max(0.0, RawFollowAccel))
            : 0.0;
        RawCmdAccelMps2 = FMath::Min(EffectiveAccelPlan, FollowAccelCeiling) + C.SpeedFeedbackGainPerS * (Goal - V);
    }

    const bool bInCornerTurn = LocalCurv > 0.0015 || FMath::Abs(In.YawRate) > 0.08;
    if (!State.bHasDriven)
    {
        State.FilteredCmdAccelMps2 = RawCmdAccelMps2;
    }
    else
    {
        double MaxJerkMps3 = A.JerkBaseG * 9.81;
        double ResponsePerS = In.bShiftActive ? A.RespShiftHz : A.RespNominalHz;
        if (bEmergencyFollowCap)
        {
            MaxJerkMps3 = A.JerkEmergG * 9.81;
            ResponsePerS = A.RespEmergHz;
        }
        else if (bContinuousFollowActive && ActiveRacecraft.FollowLaneWeight > A.FollowActiveMinLaneW)
        {
            const double BrakeUrgencyW = FMath::Max(
                SmoothStepRange(A.FollowUrgencyLeadBrakeLoMps2, 9.5, -ActiveRacecraft.LeadAccelMps2),
                SmoothStepRange(A.FollowUrgencyCmdBrakeLoMps2, 9.5, -RawCmdAccelMps2));
            if (bInCornerTurn)
            {
                MaxJerkMps3 = FMath::Lerp((RawCmdAccelMps2 < State.FilteredCmdAccelMps2) ? A.JerkFollowCornerDrop : A.JerkFollowCornerRise, A.JerkFollowCornerHi, BrakeUrgencyW);
                ResponsePerS = In.bShiftActive ? A.RespShiftHz : FMath::Lerp(A.RespFollowCornerLoHz, A.RespFollowCornerHiHz, BrakeUrgencyW);
            }
            else
            {
                MaxJerkMps3 = FMath::Lerp(A.JerkFollowStraightLo, A.JerkFollowStraightHiG * 9.81, BrakeUrgencyW);
                ResponsePerS = In.bShiftActive ? A.RespShiftHz : FMath::Lerp(A.RespFollowStrLoHz, A.RespFollowStrHiHz, BrakeUrgencyW);
            }
        }
        else
        {
            MaxJerkMps3 = A.JerkFreeG * 9.81;
            ResponsePerS = (RawCmdAccelMps2 < -A.HardBrakeRespThreshMps2) ? A.RespHardBrakeHz : (In.bShiftActive ? A.RespShiftHz : A.RespNominalHz);
        }
        const double NextAccel = FMath::FInterpTo(State.FilteredCmdAccelMps2, RawCmdAccelMps2, SafeDt, ResponsePerS);
        State.FilteredCmdAccelMps2 += FMath::Clamp(NextAccel - State.FilteredCmdAccelMps2, -MaxJerkMps3 * SafeDt, MaxJerkMps3 * SafeDt);
    }

    const double LocalGrade = bHasPlanSamples
        ? FMath::Lerp(SharedPlan.Samples[I].Grade, SharedPlan.Samples[J].Grade, Fraction) : 0.0;
    const double GravityResistN = (FMath::Abs(LocalGrade) > 1.e-5)
        ? (Car.Mass * 9.81 * FMath::Sin(FMath::Atan(LocalGrade))) : 0.0;

    TourBrakePlanner::FBrakeEnvelope PeakLatEnv = Car.BuildBrakeEnvelope();
    PeakLatEnv.LateralUse = FMath::Clamp(FMath::Max(Profile.LateralUse * A.PeakLatUseScale, A.PeakLatUseFloor) * ThermalGripScale * ThermalConservatism, A.PeakLatClampLo, 1.00);
    PeakLatEnv.DownforceUse = Profile.DownforceUse * DirtyAirDownforceScale;
    double PeakLatMps2 = FMath::Max(1.0, TourBrakePlanner::LateralAccelG(PeakLatEnv, V, 1.0) * 9.81 * CombinedWetGripScale);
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
            const double GNorm = FMath::Clamp(CosSlope * FMath::Cos(LocalCamberRad) + (V * V * (LocalVertK + LocalCurv * SinPhiIn)) / 9.81, A.GNormLo, A.GNormHi);
            PeakLatMps2 = FMath::Max(1.0, (PeakLatMps2 * GNorm + 9.81 * CosSlope * SinPhiIn) / CosPhiIn);
        }
    }

    const double RearStabilityW = 1.0 - SmoothStepRange(Profile.RearSlipDeadbandRad, Profile.RearSlipDeadbandRad + A.RearStabSpanRad, FMath::Abs(In.RearSlip));
    const double dSideDtMps2 = (State.bHasDriven && SafeDt <= A.MaxSideAccelDtS)
        ? FMath::Clamp((In.SideMps - State.PrevSideMps) / SafeDt, -A.SideAccelClampMps2, A.SideAccelClampMps2) * RearStabilityW : 0.0;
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
        State.FilteredLatAccelMps2 = FMath::FInterpTo(State.FilteredLatAccelMps2, RawLatMps2, SafeDt, A.LatFiltHz);
        State.FilteredFrontSlipAbs = FMath::FInterpTo(State.FilteredFrontSlipAbs, RawFrontSlipAbs, SafeDt, A.LatFiltHz);
    }

    const double CornerScrubSin = FMath::Sin(FMath::Min(A.ScrubMaxRad,
        0.50 * FMath::Abs(In.FilteredSteerRad)
        + A.ScrubRearGain * FMath::Max(FMath::Abs(In.RearSlip), State.FilteredFrontSlipAbs * A.ScrubRearGain)));
    const double HardBrakeScrubScale = FMath::Lerp(1.0, A.ScrubBrakeScale, SmoothStepRange(A.ScrubBrakeLo, A.ScrubBrakeHi, -State.FilteredCmdAccelMps2));
    const double CornerScrubDragN = Car.Mass * State.FilteredLatAccelMps2 * CornerScrubSin * HardBrakeScrubScale;

    const double RLat = FMath::Clamp(State.FilteredLatAccelMps2 / PeakLatMps2, 0.0, 1.0);
    const bool bIsRwdCombustion = (Car.DrivenGripFraction < PhysConst.ThreeQuarter) && (Car.AvailableDCWatts <= 1.0);
    const bool bAllowIceMaintComp = bIsRwdCombustion && bInCornerTurn
        && (V > A.IceMaintMinSpeedMps) && (LocalCurv < A.IceMaintMaxCurvInvM)
        && (!bContinuousFollowActive || ActiveRacecraft.GapErrorM > PhysConst.Quarter)
        && (V <= Goal + A.IceMaintOverspeedTolMps);
    const double IceMaintCornerW = bAllowIceMaintComp
        ? (SmoothStepRange(A.IceMaintMinSpeedMps, A.IceMaintFullSpeedMps, V)
            * SmoothStepRange(A.IceMaintRLatLo, A.IceMaintRLatHi, RLat)
            * (1.0 - SmoothStepRange(1.4, 2.8, -State.FilteredCmdAccelMps2))) : 0.0;
    const double IceCornerEngineDragN = IceMaintCornerW * FMath::Lerp(A.IceMaintDragLoN, A.IceMaintDragHiN, FMath::Clamp((V - A.IceMaintMinSpeedMps) / A.IceMaintSpeedSpanMps, 0.0, 1.0));
    const double Force = Car.Mass * State.FilteredCmdAccelMps2 + Car.Resistance(V) + GravityResistN + CornerScrubDragN + IceCornerEngineDragN + In.LocalWaterDragN;

    const double ForceDeadband = C.ForceDeadbandN;
    const double EngineCoastN = bIsRwdCombustion
        ? FMath::Lerp(A.IceCoastLoN, A.IceCoastHiN, FMath::Clamp((V - A.IceCoastMinSpeedMps) / A.IceCoastSpanMps, 0.0, 1.0))
        : (Car.bUltra ? A.UltraCoastN : ForceDeadband);
    const bool bAlreadyBraking = State.bHasDriven && (State.PrevBrake > 0.015);
    const double BrakeOnsetHysN = bAlreadyBraking
        ? A.BrakeHysBrakingN : (bInCornerTurn ? A.BrakeHysCornerN : A.BrakeHysStraightN);
    const double PlanBrakeW = SmoothStepRange(0.8, A.PlanBrakeFullAccelMps2, -AccelPlan);
    const double CmdBrakeW = SmoothStepRange(A.CmdBrakeLoAccelMps2, 4.4, -State.FilteredCmdAccelMps2);
    const double StrongBrakeW = FMath::Max(PlanBrakeW, CmdBrakeW);
    const double FollowZone1W = bContinuousFollowActive
        ? FMath::Clamp(ActiveRacecraft.FollowLaneWeight, 0.0, 1.0) : 0.0;
    const double FullCoastThresholdN = FMath::Lerp(EngineCoastN + BrakeOnsetHysN, ForceDeadband, StrongBrakeW);
    const double Zone1BrakeThresholdN = bEmergencyFollowCap
        ? ForceDeadband
        : FMath::Lerp(ForceDeadband, FullCoastThresholdN, FollowZone1W);

    double BrakeCapN = FMath::Max(A.BrakeCapFloorN, Car.BrakeCapacityN(V) * ThermalGripScale * ThermalConservatism * CombinedWetGripScale);
    if (LiveDraft > 0.01 && (Car.bUltra || Car.BrakeTorqueFrontNm > 0.0))
    {
        TourBrakePlanner::FBrakeEnvelope DraftBrakeEnv = Car.BuildBrakeEnvelope();
        DraftBrakeEnv.BrakeUse = 1.0;
        DraftBrakeEnv.DownforceUse = DirtyAirDownforceScale;
        const auto DraftDecel = TourBrakePlanner::DecelAtSpeed(DraftBrakeEnv, V, 1.0);
        BrakeCapN = FMath::Max(A.BrakeCapFloorN, (DraftDecel.FrontTireN + DraftDecel.RearTireN) * ThermalGripScale * ThermalConservatism * CombinedWetGripScale);
    }
    const double RawBrake = (Force < -Zone1BrakeThresholdN)
        ? FMath::Clamp((-Force - Zone1BrakeThresholdN) / BrakeCapN, 0.0, Profile.MaxBrakePedal) : 0.0;
    const double EarlyShedShare = FMath::Clamp(1.0 - A.EarlyShedSlope * RLat, 0.0, 1.0);
    const double FollowBrakeRescue = bContinuousFollowActive
        ? SmoothStepRange(A.FollowRescueDecelLoMps2, 7.5, -ActiveRacecraft.FollowAccelCmdMps2) : 0.0;
    const double SkillRescueCap = FMath::Clamp(Profile.TrailBrakeBlend * A.SkillRescueGain, A.SkillRescueMin, 1.0);
    const double OverspeedRescueBlend = FMath::Max(FMath::Clamp((V - Goal - A.OverspeedRescueOffMps) / A.OverspeedRescueSpanMps, 0.0, 1.0) * SkillRescueCap, FollowBrakeRescue);
    const double SevereOverspeedW = FMath::Max(FMath::Clamp((V - Goal - A.SevereOverspeedOffMps) / A.SevereOverspeedSpanMps, 0.0, 1.0), FollowBrakeRescue);
    const double EffectiveTrailExp = FMath::Lerp(Profile.TrailBrakeExponent, 0.50, SevereOverspeedW);
    const double RescueEllipseShare = FMath::Pow(FMath::Max(0.0, 1.0 - RLat * RLat), EffectiveTrailExp);
    const double EffectiveTrailBlend = FMath::Lerp(Profile.TrailBrakeBlend, FMath::Max(SkillRescueCap, SevereOverspeedW), OverspeedRescueBlend);
    const double ActiveTrailShare = FMath::Lerp(EarlyShedShare, RescueEllipseShare, EffectiveTrailBlend);
    const double CollisionBrakeUrgencyW = bEmergencyFollowCap ? 1.0
        : ((bContinuousFollowActive && ActiveRacecraft.bHasLongitudinalLead
            && ActiveRacecraft.FollowAccelCmdMps2 < -A.CollisionUrgencyBrakeLoMps2 && V > Goal + 2.0)
            ? ((1.0 - SmoothStepRange(PhysConst.ThreeQuarter, 1.35, ActiveRacecraft.InlineTtcS))
                * SmoothStepRange(A.CollisionUrgencyBrakeLoMps2, PhysConst.DefaultLatAccelMps2, -ActiveRacecraft.FollowAccelCmdMps2))
            : 0.0);
    const double EmergencyTrailFloor = CollisionBrakeUrgencyW
        * FMath::Lerp(1.0, A.EmergTrailFloorMin, FMath::Clamp((RLat - A.EmergTrailRLatStart) / A.EmergTrailRLatSpan, 0.0, 1.0));
    const double BrakeCeiling = Profile.MaxBrakePedal * FMath::Max3(ActiveTrailShare, EmergencyTrailFloor, FMath::Max(WashoutBrakeFloor, In.CbfBrakeFloor));

    const double EffPeakFrontSlipRad = Profile.PeakFrontSlipRad * WetSlipEnvelopeScale;
    const double EffSlipReserveRad = Profile.SlipReserveStartRad * WetSlipEnvelopeScale;
    const double RearBrakeScale = FMath::Clamp((EffSlipReserveRad + A.RearBrakePadRad - FMath::Abs(In.RearSlip)) / A.RearBrakeSpanRad, A.RearBrakeMinScale, 1.0);
    const double FrontBrakeRelief = (bInCornerTurn && V > A.FrontBrakeReliefMinSpeedMps && RLat > A.IceMaintRLatHi && State.FilteredFrontSlipAbs > EffPeakFrontSlipRad)
        ? FMath::Clamp((EffPeakFrontSlipRad * A.FrontBrakeSlipScale - State.FilteredFrontSlipAbs) / (EffPeakFrontSlipRad * A.FrontBrakeReliefSlipSpanFrac), A.FrontBrakeMinScale, 1.0) : 1.0;
    // Apply In.CbfBrakeFloor as a genuine braking floor for understeering outside-edge washouts
    // in multi-car racecraft (strictly neutral on Solo High laps, inside kerbs, and oversteering slides).
    const double EffRawBrake = ActiveRacecraft.bActive ? FMath::Max(RawBrake, In.CbfBrakeFloor) : RawBrake;
    double TargetBrake = FMath::Min(EffRawBrake, BrakeCeiling) * RearBrakeScale * FrontBrakeRelief;
    if (In.bShiftActive && State.PrevBrake > A.ShiftBrakeHoldMinPrevBrake)
    {
        TargetBrake = FMath::Lerp(TargetBrake, State.PrevBrake, A.ShiftBrakeHoldBlend);
    }

    const double HighLatBlend = FMath::Clamp((RLat - A.HighLatBlendLo) / A.HighLatBlendSpan, 0.0, 1.0);
    const double ExitShare = FMath::Sqrt(FMath::Max(0.0, 1.0 - FMath::Square(RLat * A.ExitShareRLatScale)));
    const double RearDownN = 0.5 * 1.225 * V * V * Car.BaseClA * Profile.DownforceUse * (1.0 - Car.FrontAeroBalance);
    const double DrivenLoadN = Car.Mass * 9.81 * Car.DrivenGripFraction + RearDownN;
    const double AttackExitGripUse = (bAttackPushActive && (!In.EffectiveThermal.bValid || In.EffectiveThermal.RearMaxFlashC < A.AttackExitFlashMaxC))
        ? FMath::Min(A.AttackExitGripCap, Profile.ThrottleGripUse * A.AttackExitGripScale) : Profile.ThrottleGripUse;
    const double DrivenGripN = FMath::Max(A.BrakeCapFloorN, DrivenLoadN * Car.DriveGrip * AttackExitGripUse * CombinedWetGripScale);
    const double DriveExcessRatio = Car.Drive(V) / DrivenGripN;
    const double SurplusBlend = FMath::Clamp((DriveExcessRatio - FMath::Max(PhysConst.Quarter, ExitShare)) / A.SurplusSpan, 0.0, 1.0);
    const double TractionMod = FMath::Lerp(1.0, FMath::Max(A.TractionFloor, ExitShare), HighLatBlend * SurplusBlend);

    const double ThrottleSlip = In.Stress;
    const double RearFlashHeatW = In.EffectiveThermal.bValid ? SmoothStepRange(A.RearFlashHeatLoC, A.RearFlashHeatHiC, In.EffectiveThermal.RearMaxFlashC) : 0.0;
    const double SlipGain = FMath::Lerp(C.SlipGainCool, C.SlipGainHot, RearFlashHeatW);
    const double SlipStartRad = EffSlipReserveRad - A.SlipStartBasePadRad - A.SlipStartHeatPadRad * RearFlashHeatW;

    double RearFlashStabilityThrottleScale = 1.0;
    const double AbsRearSlipRad = FMath::Abs(In.RearSlip);
    if (bRearFlashHot && AbsRearSlipRad > C.HotRearSlipOnsetRad)
    {
        const double FormulaScale = FMath::Clamp(
            1.0 - C.HotRearThrottleSlopePerC * (In.EffectiveThermal.RearMaxFlashC - EffRearFlashOnsetC),
            C.HotRearThrottleMinScale, 1.0);
        const double SlipEngageW = SmoothStepRange(C.HotRearSlipOnsetRad, C.HotRearSlipFullRad, AbsRearSlipRad);
        RearFlashStabilityThrottleScale = FMath::Lerp(1.0, FormulaScale, SlipEngageW);
    }

    const double PowerToWeight = In.Capability.bValid
        ? FMath::Max(100.0, In.Capability.PowerToWeightWPerKg)
        : (FMath::Max(Car.Power, Car.AvailableDCWatts) / FMath::Max(100.0, Car.Mass));
    const double HighSpeedFloorBlend = SmoothStepRange(C.YawGuardLowSpeedFloorBlendLoMps, C.YawGuardLowSpeedFloorBlendHiMps, V);
    const double EffYawFloorBase = FMath::Lerp(C.YawGuardLowSpeedThrottleFloor, C.YawGuardThrottleFloorBase, HighSpeedFloorBlend);
    const double UniversalYawThrottleFloor = FMath::Clamp(
        EffYawFloorBase * FMath::Min(1.0, C.YawGuardRefPowerToWeight / PowerToWeight),
        C.YawGuardThrottleFloorMin, EffYawFloorBase);
    // In extreme post-contact/oversteer spins (|RearSlip| > 0.24..0.38 rad), smoothly cut drive torque to 0.0
    // so rear tires stop spinning and regain lateral grip (strictly neutral below 0.24 rad).
    const double DeepSpinThrottleScale = 1.0 - SmoothStepRange(C.YawGuardDeepSpinCutLoRad, C.YawGuardDeepSpinCutHiRad, AbsRearSlipRad);
    const double UniversalOversteerThrottleScale = FMath::Lerp(1.0, UniversalYawThrottleFloor, In.HighSpeedYawGuardW) * DeepSpinThrottleScale;

    const double SlipThrottleScale = FMath::Clamp(1.0 - FMath::Max(0.0, ThrottleSlip - SlipStartRad) * SlipGain, 0.0, 1.0)
        * RearFlashStabilityThrottleScale * UniversalOversteerThrottleScale;
    const double FrontPushLift = (In.OutwardErrM > A.FrontPushOutwardMinM && (In.FrontUndersteerExcessRad > A.FrontPushUndersteerMinRad || FMath::Abs(In.FrontSlip) > Profile.PeakFrontSlipRad))
        ? FMath::Clamp(1.0 - (In.OutwardErrM - A.FrontPushOutwardMinM) * 0.50, PhysConst.Quarter, 1.0) : 1.0;

    const bool bBrakeInterlock = (TargetBrake > 0.005) || (State.bHasDriven && State.PrevBrake > 0.002);
    double RawPedal = (bBrakeInterlock || Force <= ForceDeadband) ? 0.0 : Car.Pedal(Force - ForceDeadband, V);
    if (!bBrakeInterlock && AccelPlan >= A.PedalBoostMinAccelPlanMps2 && V < Goal - A.PedalUnderGoalMarginMps && RawPedal > A.PedalBoostMinRawPedal)
    {
        RawPedal = FMath::Clamp(RawPedal + FMath::Clamp((Goal - V - A.PedalUnderGoalMarginMps) * C.PedalUnderGoalGain, 0.0, C.PedalUnderGoalMaxBoost), 0.0, 1.0);
    }
    const double MistakeThrottleScale = FMath::Clamp(ActiveRacecraft.MistakeExitThrottleScale, A.MistakeThrottleMin, 1.0);
    const double HumanExitThrottleScale = FMath::Clamp(HumanVar.ExitThrottleScale, A.HumanExitThrottleMin, 1.0);
    double TargetThrottle = RawPedal * TractionMod * SlipThrottleScale * FrontPushLift * In.CbfThrottleScale * MistakeThrottleScale * HumanExitThrottleScale;

    if (In.ActiveGravelFraction > TourDrive::AiSurfaceActiveThreshold)
    {
        const double GravelCap = FMath::Lerp(1.0, TourDrive::AiGravelThrottleCap, In.ActiveGravelFraction);
        TargetThrottle = FMath::Min(TargetThrottle, GravelCap);
        if (!bBrakeInterlock && TargetBrake <= 0.01 && V < TourDrive::AiGravelEscapeSpeedMps)
        {
            TargetThrottle = FMath::Max(TargetThrottle, FMath::Min(GravelCap, A.GravelEscapeThrottleFloor * In.ActiveGravelFraction));
        }
    }

    if (!State.bHasDriven)
    {
        State.PrevThrottle = TargetThrottle;
        State.PrevBrake = TargetBrake;
        State.TimeSinceThrottleS = (State.PrevThrottle > 0.08) ? 0.0 : 1.0;
        State.TimeSinceBrakeS = (State.PrevBrake > A.BrakeActiveThresh) ? 0.0 : 1.0;
        State.bHasDriven = true;
    }
    else
    {
        State.TimeSinceThrottleS = (State.PrevThrottle > 0.08) ? 0.0 : (State.TimeSinceThrottleS + SafeDt);
        State.TimeSinceBrakeS = (State.PrevBrake > A.BrakeActiveThresh) ? 0.0 : (State.TimeSinceBrakeS + SafeDt);

        const bool bHeavyBrakingOnset = (TargetBrake > A.HeavyBrakeOnsetMinBrake) && (RawCmdAccelMps2 < -A.HeavyBrakeOnsetDecelMps2);
        const bool bWasOnThrottle = State.PrevThrottle > (bContinuousFollowActive ? 0.03 : A.ThrottleActiveThresh);
        if (TargetBrake > 0.01)
        {
            if (bEmergencyFollowCap || !bContinuousFollowActive || bHeavyBrakingOnset)
                State.PrevThrottle = 0.0;
            else
            {
                State.PrevThrottle = FMath::Max(0.0, State.PrevThrottle - C.ThrottleOffDecayPerS * SafeDt);
                if (State.PrevThrottle < A.ThrottleOffZeroSnap) State.PrevThrottle = 0.0;
            }
        }
        else
        {
            const double ThrottleRate = TargetThrottle > State.PrevThrottle ? Profile.ThrottleRampPerS : C.ThrottleReleaseRatePerS;
            State.PrevThrottle = FMath::Clamp(
                State.PrevThrottle + FMath::Clamp(TargetThrottle - State.PrevThrottle, -ThrottleRate * SafeDt, ThrottleRate * SafeDt), 0.0, 1.0);
        }

        const bool bCornerCoastDwell = bContinuousFollowActive && bInCornerTurn && !bEmergencyFollowCap
            && (AccelPlan > A.CoastDwellAccelMps2) && (ActiveRacecraft.LeadAccelMps2 > A.CoastDwellAccelMps2)
            && (State.TimeSinceThrottleS < A.CoastDwellTimeS) && (TargetBrake < 0.08);
        const double EffectiveTargetBrake = ((bWasOnThrottle || bCornerCoastDwell) && !bEmergencyFollowCap) ? 0.0 : TargetBrake;
        const bool bSmallMidCornerRipple = bInCornerTurn && !bEmergencyFollowCap
            && State.PrevBrake > 0.03 && EffectiveTargetBrake > State.PrevBrake
            && (EffectiveTargetBrake - State.PrevBrake) < A.BrakeRippleMaxDelta;
        const double CornerBrakeAttack = bContinuousFollowActive
            ? FMath::Lerp(A.CornerBrakeMinRate, A.CornerBrakeMaxRate, FMath::Clamp(EffectiveTargetBrake / A.CornerBrakeFullTargetRef, 0.0, 1.0))
            : A.CornerBrakeFreeAirRate;
        const double HeavyBrakeBoost = SmoothStepRange(A.HeavyBrakeBoostLoMps2, A.HeavyBrakeBoostHi, -RawCmdAccelMps2);
        double BaseStraightBrakeAttack = C.BrakeAttackStraightPerS;
        double EffBrakeReleaseRate = Profile.BrakeReleaseRatePerS;
        if ((bWetFieldActive || bWetAttenuated) && !bEmergencyFollowCap)
        {
            // Wave 2B: Progressive wet brake-pressure squeeze (~4.5 /s) & release (~4.2 /s) keeps front
            // load transfer smooth on wet/transitioning asphalt, preventing shock lockup, sudden front unload,
            // and dynamic-rain brake spikes (strictly neutral on dry asphalt and in collision emergencies!).
            const double TrackMeanWet = bWetFieldActive ? FMath::Clamp(In.WetnessField->MeanTrackWetness, 0.0, 1.0) : 0.0;
            const double WetActivity = FMath::Max3(1.0 - CombinedWetGripScale, In.PerceivedWetness, TrackMeanWet);
            const double WetBrakeSqueezeW = SmoothStepRange(0.01, 0.12, WetActivity);
            // Gentle weather-transition / cruise modulation stays <= 4.5/s (velvety smooth pedal delta),
            // while genuine heavy braking zones (V > VTarget + 1.2 m/s) ramp crisply to 11.5/s (zero +6 m onset lag).
            const double BrakeUrgencyW = SmoothStepRange(2.5, 8.0, FMath::Max(0.0, -RawCmdAccelMps2));
            const double ReleaseUrgencyW = SmoothStepRange(0.25, 0.70, FMath::Max(0.0, State.PrevBrake - EffectiveTargetBrake));
            const double WetAttackTarget = FMath::Lerp(4.5, 9.0, BrakeUrgencyW);
            const double WetReleaseTarget = FMath::Lerp(4.4, 7.8, ReleaseUrgencyW);
            BaseStraightBrakeAttack = FMath::Lerp(C.BrakeAttackStraightPerS, WetAttackTarget, WetBrakeSqueezeW);
            EffBrakeReleaseRate = FMath::Lerp(Profile.BrakeReleaseRatePerS, WetReleaseTarget, WetBrakeSqueezeW);
        }
        const double BrakeAttackRate = bEmergencyFollowCap ? C.BrakeAttackEmergencyPerS
            : (bSmallMidCornerRipple ? C.BrakeAttackRipplePerS
                : (bInCornerTurn ? FMath::Min(BaseStraightBrakeAttack, FMath::Lerp(CornerBrakeAttack, C.BrakeAttackCornerHighPerS, HeavyBrakeBoost))
                    : BaseStraightBrakeAttack));
        const double BrakeRate = EffectiveTargetBrake > State.PrevBrake ? BrakeAttackRate : EffBrakeReleaseRate;
        State.PrevBrake = FMath::Clamp(
            State.PrevBrake + FMath::Clamp(EffectiveTargetBrake - State.PrevBrake, -BrakeRate * SafeDt, BrakeRate * SafeDt), 0.0, 1.0);
        if (State.PrevBrake < 0.002 && EffectiveTargetBrake <= 0.002) State.PrevBrake = 0.0;
        if (State.PrevBrake > 0.0) State.PrevThrottle = 0.0;
        State.SteadyBrakeTimeS = (State.PrevBrake >= 0.50) ? (State.SteadyBrakeTimeS + SafeDt)
            : ((State.PrevBrake < A.SteadyBrakeResetThresh) ? 0.0 : State.SteadyBrakeTimeS);
    }

    Out.Throttle = float(State.PrevThrottle);
    Out.Brake = float(State.PrevBrake);
    Out.LateralUtilRatio = RLat;
    Out.TrailBrakeShare = ActiveTrailShare;
    Out.bTrailBraking = (Out.Brake > 0.05f) && (RLat > A.TrailBrakeRLatMin);
    return Out;
}

FCooldownCruiseOutput FTourAILongitudinalArbitrator::EvaluateCooldownCruise(const FCooldownCruiseInput& In)
{
    const FLongitudinalConfig& C = LongitudinalCal::Cfg;
    const LongDetail::FActuatorConfig& A = LongDetail::ActCfg;

    FCooldownCruiseOutput Out;
    const double MaxCruiseMps = FMath::Max(A.CooldownMinCruiseSpeedMps, In.MaxCruiseSpeedKph / 3.6);
    const double V = FMath::Max(0.0, In.SpeedMps);
    double SafeCornerSpeedMps = MaxCruiseMps;
    double EmergencyBrakeDemand = 0.0;

    const double SafeEmergDecel = FMath::Clamp(In.EffectiveBrakeDecelMps2 * A.CooldownEmergDecelScale, 5.5, 10.5);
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

        const double LocalPlanV = SamplePlanSpeedAtM(BaseStationM) * C.CooldownCornerSafetyScale;
        SafeCornerSpeedMps = FMath::Min(SafeCornerSpeedMps, LocalPlanV);

        const double CooldownAdaptiveHorizonM = FMath::Clamp(
            ComputeAdaptiveBrakeLookaheadM(V, FMath::Max(A.CooldownMinEmergDecelMps2, In.EffectiveBrakeDecelMps2 * A.CooldownEmergDecelScale)),
            C.CooldownLookaheadHorizonM,
            AdaptiveBrakeLookaheadMaxM);
        for (double LookM = C.CooldownLookaheadStepM; LookM <= CooldownAdaptiveHorizonM; LookM += C.CooldownLookaheadStepM)
        {
            const double RawFutCornerV = SamplePlanSpeedAtM(BaseStationM + LookM) * C.CooldownCornerSafetyScale;
            const double FutCruiseV = FMath::Min(MaxCruiseMps, RawFutCornerV);
            const double VComfortHere = FMath::Sqrt(FutCruiseV * FutCruiseV + 2.0 * C.CooldownComfortDecelMps2 * LookM);
            SafeCornerSpeedMps = FMath::Min(SafeCornerSpeedMps, VComfortHere);

            if (V > RawFutCornerV + A.CooldownOverspeedMarginMps)
            {
                const double ReqDecelMps2 = (V * V - RawFutCornerV * RawFutCornerV) / FMath::Max(A.CooldownReqDecelMinDenomM, 2.0 * (LookM - A.CooldownBrakeLookPadM));
                if (ReqDecelMps2 > C.CooldownComfortDecelMps2 * 1.15)
                {
                    const double RawEmerg = FMath::Clamp(ReqDecelMps2 / FMath::Max(A.CooldownMinBrakeDecelFloorMps2, In.EffectiveBrakeDecelMps2), 0.0, C.CooldownEmergencyBrakeCap);
                    EmergencyBrakeDemand = FMath::Max(EmergencyBrakeDemand, RawEmerg);
                }
            }
        }
    }
    else if (In.Route && In.Route->Length > 100.0 && In.Route->Points.Num() >= 4)
    {
        for (double LookM = 0.0; LookM <= 160.0; LookM += 20.0)
        {
            const FVector2D P0 = In.Route->At(In.RoadAlongCm + LookM * 100.0 - 1200.0);
            const FVector2D P1 = In.Route->At(In.RoadAlongCm + LookM * 100.0);
            const FVector2D P2 = In.Route->At(In.RoadAlongCm + LookM * 100.0 + 1200.0);
            const FVector2D VA = P1 - P0;
            const FVector2D VB = P2 - P1;
            const double Den = VA.Size() * VB.Size() * (VA + VB).Size();
            const double K = (Den > 1.e-3) ? (200.0 * FMath::Abs(FVector2D::CrossProduct(VA, VB)) / Den) : 0.0;
            const double CornerV = FMath::Sqrt(A.CooldownFallbackLatAccelMps2 / FMath::Max(1.e-4, K));
            const double VHere = FMath::Sqrt(CornerV * CornerV + 2.0 * C.CooldownComfortDecelMps2 * LookM);
            SafeCornerSpeedMps = FMath::Min(SafeCornerSpeedMps, VHere);
            if (LookM > A.CooldownFallbackMinLookM && V > CornerV + A.CooldownOverspeedMarginMps)
            {
                const double ReqDecel = (V * V - CornerV * CornerV) / FMath::Max(A.CooldownReqDecelMinDenomM, 2.0 * (LookM - A.CooldownBrakeLookPadM));
                if (ReqDecel > C.CooldownComfortDecelMps2 * 1.15)
                {
                    EmergencyBrakeDemand = FMath::Max(EmergencyBrakeDemand,
                        FMath::Clamp(ReqDecel / FMath::Max(A.CooldownMinBrakeDecelFloorMps2, In.EffectiveBrakeDecelMps2), 0.0, C.CooldownEmergencyBrakeCap));
                }
            }
        }
    }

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
            if (Ds < -A.CooldownRearScanDistM || Ds > 48.0) continue;
            const double CombW = In.CarHalfWidthM + Other.HalfWidthM;
            const double Dlat = Other.LateralM - In.EgoLateralM;
            if (FMath::Abs(Dlat) < CombW + 1.60)
            {
                const double PushSign = (Dlat >= 0.0) ? -1.0 : +1.0;
                const double Prox = FMath::Clamp(1.0 - FMath::Abs(Ds) / 40.0, 0.0, 1.0);
                AvoidLatM = FMath::Clamp(AvoidLatM + PushSign * A.CooldownAvoidLatPushM * Prox, -MaxSafeLatM, MaxSafeLatM);
                if (Ds > 0.0 && FMath::Abs(Dlat) < CombW + 0.85)
                {
                    const double CombLen = CombinedLongitudinalExtentM(PhysConst.DefaultCarHalfLenM, PhysConst.DefaultRearOverhangM,
                        Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), Ds);
                    const double BumperGapM = FMath::Max(0.0, Ds - CombLen);
                    const double SafeFollowV = FMath::Sqrt(Other.SpeedMps * Other.SpeedMps
                        + 2.0 * SafeEmergDecel * FMath::Max(0.0, BumperGapM - A.CooldownFollowGapBufferM));
                    TargetSpeedMps = FMath::Min(TargetSpeedMps, FMath::Max(0.0, SafeFollowV));
                    if (BumperGapM < 28.0 && V > Other.SpeedMps + A.CooldownOverspeedMarginMps)
                    {
                        const double ReqCarDecel = (V * V - Other.SpeedMps * Other.SpeedMps) / FMath::Max(A.CooldownCarDecelMinDenomM, 2.0 * FMath::Max(1.0, BumperGapM - A.CooldownCarDecelGapPadM));
                        if (ReqCarDecel > C.CooldownComfortDecelMps2)
                        {
                            EmergencyBrakeDemand = FMath::Max(EmergencyBrakeDemand,
                                FMath::Clamp(ReqCarDecel / FMath::Max(A.CooldownMinBrakeDecelFloorMps2, In.EffectiveBrakeDecelMps2), 0.0, C.CooldownEmergencyBrakeCap));
                        }
                    }
                }
            }
        }
    }

    const double ErrKph = (TargetSpeedMps - V) * 3.6;
    const float NormalThrottle = FMath::Clamp(float(ErrKph * 0.025), 0.0f, float(C.CooldownMaxThrottle));
    const float NormalBrake = FMath::Clamp(float((-ErrKph - A.CooldownNormalBrakeDeadbandKph) * 0.012), 0.0f, float(C.CooldownNormalBrakeCap));
    const float FinalBrake = FMath::Clamp(FMath::Max(NormalBrake, float(EmergencyBrakeDemand)), 0.0f, float(C.CooldownEmergencyBrakeCap));
    const float FinalThrottle = (FinalBrake > 0.01f) ? 0.0f : NormalThrottle;

    Out.TargetSpeedKph = TargetSpeedMps * 3.6;
    Out.SafeCornerSpeedKph = SafeCornerSpeedMps * 3.6;
    Out.AvoidLateralM = AvoidLatM;
    Out.Throttle = FinalThrottle;
    Out.Brake = FinalBrake;
    Out.bEmergencyCornerBraking = (EmergencyBrakeDemand > C.CooldownNormalBrakeCap + A.CooldownEmergFlagMargin);
    return Out;
}
}
