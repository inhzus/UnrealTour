#include "TourAITacticalPlanner.h"
#include "TourAISpatialField.h"

namespace TourAI
{
namespace TacticalDetail
{
    // Named SI calibration constants for Wave 1 High-Speed Aero Commitment,
    // Vertical-Crest Unloading Guard, and Safe C6 Clean-Air Wake Escape (Item 326).
    namespace TacticalCal
    {
        struct FTacticalPlannerConfig
        {
            double GravityMps2;
            double SweeperPreviewBackM;
            double SweeperPreviewAheadM;
            double SweeperLocalBrakeCheckM;
            double SweeperPreviewStepM;
            double SweeperMinEgoSpeedMps;
            double SweeperMinRefSpeedMps;
            double SweeperMinRefAccelMps2;
            double SweeperPeakAeroLatG;
            double RoadCurvFiniteDiffStepM;
            double CrestPreviewBackM;
            double CrestPreviewAheadM;
            double CrestMinEgoSpeedMps;
            double CrestUnloadThresholdG;
            double CrestUnloadVertCurvFloorInvM;
            double CleanAirMinOffsetM;
            double CleanAirMaxOffsetM;
            double CleanAirCoolMaxOffsetM;
            double CleanAirDraftOffsetGainM;
            double CleanAirMaxCurvRatio;
            double CleanAirStraightCurvInvM;
            double CleanAirCurvCheckSpanM;
            double CleanAirCurvCheckStepM;
            double PullOutTimeBeforeBrakeS;
            double PullOutBaseBufferM;
            double PullOutDistMinM;
            double PullOutDistMaxM;
            double PullOutWindowMarginM;
            double TowStayMinGapM;
            double TowStayMaxGapM;
            double TowStayFastCloseGapM;
            double TowStayFastCloseMps;
            double TowStayMaxClosingMps;
            double SprinterTireMgmtCeiling;
            double SprinterTireMgmtFull;
            double TireMasterMinMgmt;
            double TireMasterFullMgmt;
            double SprinterL1CornerPaceBoost;
            double TireMasterL1ConserveTrim;
            double SprinterLateFadeTreadOnC;
            double SprinterLateFadeTreadFullC;
            double SprinterLateFadeL2Trim;
            double SprinterLateFadeL3Trim;
            double ThermalFadeSensSprinter;
            double ThermalFadeSensMaster;
            double ThermalPaceScaleMax;
            double ThermalPaceScaleMin;
            double PressureTriggerThresholdHigh;
            double PressureTriggerThresholdNonHigh;
            double PressureMinSustainedHighS;
            double PressureMinSustainedNonHighS;
            double PressureMistakeCooldownS;
            double PressureDeadAsternGapM;
            double PressureDeadAsternLatPadM;
            double PressureSafeApexWideMinM;
            double PressureSafeApexWideMaxM;
            double PressureSafeApexWhiteLinePadM;
            double PressureSafeExitThrottleMin;
            double PressureSafeExitThrottleMax;
            double PressureApexLateralNeighborM;
            double PressureApexLatThreatPadM;
            double PressureApexWideMaxApexSpeedMps;
        };
        inline constexpr FTacticalPlannerConfig Cfg = {
            .GravityMps2 = 9.81,
            .SweeperPreviewBackM = -25.0,
            .SweeperPreviewAheadM = 145.0,
            .SweeperLocalBrakeCheckM = 60.0,
            .SweeperPreviewStepM = 10.0,
            .SweeperMinEgoSpeedMps = 45.0,
            .SweeperMinRefSpeedMps = 42.0,
            .SweeperMinRefAccelMps2 = -5.5,
            .SweeperPeakAeroLatG = 1.20,
            .RoadCurvFiniteDiffStepM = 20.0,
            .CrestPreviewBackM = -35.0,
            .CrestPreviewAheadM = 145.0,
            .CrestMinEgoSpeedMps = 50.0,
            .CrestUnloadThresholdG = 0.20,
            .CrestUnloadVertCurvFloorInvM = -0.008,
            .CleanAirMinOffsetM = 0.55,
            .CleanAirMaxOffsetM = 0.85,
            .CleanAirCoolMaxOffsetM = 0.80,
            .CleanAirDraftOffsetGainM = 0.35,
            .CleanAirMaxCurvRatio = 1.03,
            .CleanAirStraightCurvInvM = 0.0022,
            .CleanAirCurvCheckSpanM = 80.0,
            .CleanAirCurvCheckStepM = 20.0,
            .PullOutTimeBeforeBrakeS = 0.95,
            .PullOutBaseBufferM = 22.0,
            .PullOutDistMinM = 52.0,
            .PullOutDistMaxM = 105.0,
            .PullOutWindowMarginM = 35.0,
            .TowStayMinGapM = 5.2,
            .TowStayMaxGapM = 42.0,
            .TowStayFastCloseGapM = 5.5,
            .TowStayFastCloseMps = 1.2,
            .TowStayMaxClosingMps = 2.05,
            .SprinterTireMgmtCeiling = 0.45,
            .SprinterTireMgmtFull = 0.25,
            .TireMasterMinMgmt = 0.85,
            .TireMasterFullMgmt = 0.96,
            .SprinterL1CornerPaceBoost = 0.0035,
            .TireMasterL1ConserveTrim = 0.0025,
            .SprinterLateFadeTreadOnC = 80.0,
            .SprinterLateFadeTreadFullC = 88.0,
            .SprinterLateFadeL2Trim = 0.0045,
            .SprinterLateFadeL3Trim = 0.0075,
            .ThermalFadeSensSprinter = 1.15,
            .ThermalFadeSensMaster = 0.55,
            .ThermalPaceScaleMax = 1.0040,
            .ThermalPaceScaleMin = 0.9400,
            .PressureTriggerThresholdHigh = 0.48,
            .PressureTriggerThresholdNonHigh = 0.36,
            .PressureMinSustainedHighS = 2.00,
            .PressureMinSustainedNonHighS = 1.20,
            .PressureMistakeCooldownS = 36.0,
            .PressureDeadAsternGapM = 4.50,
            .PressureDeadAsternLatPadM = 0.35,
            .PressureSafeApexWideMinM = 0.35,
            .PressureSafeApexWideMaxM = 0.55,
            .PressureSafeApexWhiteLinePadM = 1.40,
            .PressureSafeExitThrottleMin = 0.82,
            .PressureSafeExitThrottleMax = 0.88,
            .PressureApexLateralNeighborM = 8.50,
            .PressureApexLatThreatPadM = 3.20,
            .PressureApexWideMaxApexSpeedMps = 38.0
        };
    }

    // Consolidated horizon evaluation & cognitive pressure parameters (Item 355 RFC cleanup).
    struct FTacticalHorizonConfig
    {
        double ThermalFlashTriggerPadC;
        double ThermalRearTriggerPadC;
        double ThermalTreadTriggerPadC;
        double Lap1SurvivalEndM;
        double OverheatFlashSpanC;
        double OverheatTreadSpanC;
        double ColdTreadOnsetC;
        double ColdTreadSpanC;
        double GripDeficitCap;
        double UrgencyRelaxScale;
        double SprinterWeightFloor;
        double TireMasterWeightFloor;
        double TireMasterL1GripTrim;
        double GripTrimFlash;
        double GripTrimTread;
        double GripTrimCold;
        double GripTrimWear;
        double GripTrimDeficit;
        double GripConservMin;
        double PaceTrimFlash;
        double PaceTrimTread;
        double PaceTrimCold;
        double PaceTrimWear;
        double PaceTrimDeficit;
        double RearExitFlashOnsetC;
        double RearExitFlashSpanC;
        // Race-phase strategic bounds
        double PhaseLap1PassThresh;
        double PhaseLap1SbsExtraM;
        double PhaseLap1DefScale;
        double PhaseClosePassThresh;
        double PhaseCloseDefScale;
        double PhaseThermPassThresh;
        double PhaseThermSbsExtraM;
        double PhaseThermDefScale;
        double PhaseMidPassThresh;
        // Horizon query & synthetic fallback
        double HorizonMinM;
        double HorizonMaxM;
        double HorizonBaseSpeedMps;
        double HorizonSpeedGainS;
        double LinkedHandoverGapM;
        double TightHairpinEntryM;
        double TightHairpinMidCurv;
        double SweeperC0EntryM;
        double SweeperC1EntryM;
        double SweeperFastApexMps;
        double EssesMaxPassScore;
        double EssesMinLatG;
        double EssesMinSpeedMps;
        double EssesMaxEntryM;
        double SweeperFallbackSpeedMps;
        // Lead read, tow-stay, exit-leverage, proactive V-line & dirty-air escape
        double LeadMoveInsideVelMps;
        double LeadMinInsideRoomPadM;
        double LeadBeforeTurnEntryM;
        double LeadBeforeTurnApexM;
        double LeadDefOffPlanLoM;
        double LeadDefInsideRoomPadM;
        double LeadDefOffPlanHiM;
        double LeadDefEdgePadM;
        double LeadDefEdgeLatFloorM;
        double LeadDefTightEdgeM;
        double LeadDefTightPlanM;
        double StraightNearCurvMax;
        double PotentialTowDraftMin;
        double PullOutBehindPastM;
        double PullOutCloseGapM;
        double NextCornerGoodPass;
        double LowEntryPassThresh;
        double ExitSetupMinLev;
        double ExitSetupEntryM;
        double ExitSetupExitM;
        double ExitSetupHighLev;
        double ExitSetupHighEntryM;
        double VLineMinLeverage;
        double VLineMaxApexMps;
        double VLineMaxEntryM;
        double VLineMinExitM;
        double VLineMinGapM;
        double VLineMinTimeGapS;
        double VLineMaxTimeGapS;
        double VLineMinSpeedRefMps;
        double VLineLevHi;
        double VLineOffBaseM;
        double VLineOffLevGainM;
        double VLineOffStyleGainM;
        double VLineOffMinM;
        double VLineOffMaxM;
        double VLineSafeEdgePadM;
        double VLineMinActualOffM;
        double DirtyEscapeHotDraftMin;
        double DirtyEscapeCoolDraftMin;
        double DirtyEscapeMinGapM;
        double DirtyEscapeHotGapMaxM;
        double DirtyEscapeCoolGapMaxM;
        double DirtyEscapeHotSpeedMps;
        double DirtyEscapeCoolSpeedMps;
        double DirtyEscapeMidCurvMax;
        double DirtyEscapeHotApexMps;
        double DirtyEscapeCoolApexMps;
        double DirtyEscapeHotLatG;
        double DirtyEscapeCoolLatG;
        double DirtyEscapeEntryM;
        double DirtyEscapeBoundPadM;
        double DirtyEscapeBoundCapM;
        // Pressure & micro-mistake dynamics
        double PressureRefSpeedFloorMps;
        double RearPursuerMaxGapM;
        double RearPursuerMaxTimeS;
        double RearQuarterMaxGapM;
        double InlineAheadBlockGapM;
        double DirtyBrakeDraftMin;
        double DirtyBrakeAccelMax;
        double DirtyBrakeFlashMinC;
        double GapIntensityCeilS;
        double GapIntensitySpanS;
        double GapIntensityLo;
        double GapIntensityHi;
        double ActiveDefIntensity;
        double SbsIntensity;
        double DirtyBrakeIntensity;
        double ThermalAmpOnsetC;
        double ThermalAmpSlope;
        double ThermalAmpMax;
        double TargetStressGain;
        double StressRiseGain;
        double CleanAirDwellDecay;
        double CleanAirStressDecay;
        double MistakeMinSpeedMps;
        double BrakeWinDistM;
        double BrakeWinApexLoM;
        double BrakeWinApexHiM;
        double ExitWinApexM;
        double ExitWinExitM;
        double MistakeMaxApexMps;
        double RearHeatAssistGain;
        double StressRollSpan;
        double StressThreshCap;
        double MinValidWideOffM;
        double MistakeDurLoS;
        double MistakeDurHiS;
        double MistakePostPressureKeep;
        double DirtyEscapeFrontFlashPadC;
        double DirtyEscapeThermalRecoveryBoostM;
        double DirtyEscapeHotTireMgmtGainM;
        double CleanAirMetricDenomFloor;
        double MistakeExitHesitationRollThresh;
        double MistakeExitHesitationRearFlashC;
    };

    inline constexpr FTacticalHorizonConfig HorCfg = {
        .ThermalFlashTriggerPadC  = 4.0,
        .ThermalRearTriggerPadC   = 6.0,
        .ThermalTreadTriggerPadC  = 3.0,
        .Lap1SurvivalEndM         = 900.0,
        .OverheatFlashSpanC       = 22.0,
        .OverheatTreadSpanC       = 14.0,
        .ColdTreadOnsetC          = 73.0,
        .ColdTreadSpanC           = 18.0,
        .GripDeficitCap           = 0.20,
        .UrgencyRelaxScale        = 0.75,
        .SprinterWeightFloor      = 0.25,
        .TireMasterWeightFloor    = 0.35,
        .TireMasterL1GripTrim     = 0.0020,
        .GripTrimFlash            = 0.028,
        .GripTrimTread            = 0.018,
        .GripTrimCold             = 0.022,
        .GripTrimWear             = 0.035,
        .GripTrimDeficit          = 0.32,
        .GripConservMin           = 0.91,
        .PaceTrimFlash            = 0.022,
        .PaceTrimTread            = 0.014,
        .PaceTrimCold             = 0.015,
        .PaceTrimWear             = 0.028,
        .PaceTrimDeficit          = 0.24,
        .RearExitFlashOnsetC      = 108.0,
        .RearExitFlashSpanC       = 22.0,
        .PhaseLap1PassThresh      = 0.55,
        .PhaseLap1SbsExtraM       = 0.25,
        .PhaseLap1DefScale        = 0.85,
        .PhaseClosePassThresh     = 0.28,
        .PhaseCloseDefScale       = 1.20,
        .PhaseThermPassThresh     = 0.44,
        .PhaseThermSbsExtraM      = 0.10,
        .PhaseThermDefScale       = 0.90,
        .PhaseMidPassThresh       = 0.36,
        .HorizonMinM              = 350.0,
        .HorizonMaxM              = 650.0,
        .HorizonBaseSpeedMps      = 30.0,
        .HorizonSpeedGainS        = 6.0,
        .LinkedHandoverGapM       = 120.0,
        .TightHairpinEntryM       = 145.0,
        .TightHairpinMidCurv      = 0.0155,
        .SweeperC0EntryM          = 155.0,
        .SweeperC1EntryM          = 135.0,
        .SweeperFastApexMps       = 46.0,
        .EssesMaxPassScore        = 0.28,
        .EssesMinLatG             = 1.32,
        .EssesMinSpeedMps         = 33.0,
        .EssesMaxEntryM           = 120.0,
        .SweeperFallbackSpeedMps  = 42.0,
        .LeadMoveInsideVelMps     = 0.45,
        .LeadMinInsideRoomPadM    = 0.85,
        .LeadBeforeTurnEntryM     = 8.0,
        .LeadBeforeTurnApexM      = 24.0,
        .LeadDefOffPlanLoM        = 0.90,
        .LeadDefInsideRoomPadM    = 1.35,
        .LeadDefOffPlanHiM        = 1.60,
        .LeadDefEdgePadM          = 0.55,
        .LeadDefEdgeLatFloorM     = 1.00,
        .LeadDefTightEdgeM        = 3.4,
        .LeadDefTightPlanM        = 0.45,
        .StraightNearCurvMax      = 0.0028,
        .PotentialTowDraftMin     = 0.12,
        .PullOutBehindPastM       = -30.0,
        .PullOutCloseGapM         = 22.0,
        .NextCornerGoodPass       = 0.55,
        .LowEntryPassThresh       = 0.44,
        .ExitSetupMinLev          = 0.42,
        .ExitSetupEntryM          = 155.0,
        .ExitSetupExitM           = 15.0,
        .ExitSetupHighLev         = 0.65,
        .ExitSetupHighEntryM      = 170.0,
        .VLineMinLeverage         = 0.38,
        .VLineMaxApexMps          = 50.0,
        .VLineMaxEntryM           = 125.0,
        .VLineMinExitM            = 0.0,
        .VLineMinGapM             = 6.0,
        .VLineMinTimeGapS         = 0.30,
        .VLineMaxTimeGapS         = 0.95,
        .VLineMinSpeedRefMps      = 15.0,
        .VLineLevHi               = 0.85,
        .VLineOffBaseM            = 0.52,
        .VLineOffLevGainM         = 0.24,
        .VLineOffStyleGainM       = 0.14,
        .VLineOffMinM             = 0.50,
        .VLineOffMaxM             = 0.90,
        .VLineSafeEdgePadM        = 0.95,
        .VLineMinActualOffM       = 0.35,
        .DirtyEscapeHotDraftMin   = 0.11,
        .DirtyEscapeCoolDraftMin  = 0.14,
        .DirtyEscapeMinGapM       = 6.5,
        .DirtyEscapeHotGapMaxM    = 39.0,
        .DirtyEscapeCoolGapMaxM   = 35.0,
        .DirtyEscapeHotSpeedMps   = 43.0,
        .DirtyEscapeCoolSpeedMps  = 45.0,
        .DirtyEscapeMidCurvMax    = 0.0088,
        .DirtyEscapeHotApexMps    = 38.0,
        .DirtyEscapeCoolApexMps   = 40.0,
        .DirtyEscapeHotLatG       = 1.14,
        .DirtyEscapeCoolLatG      = 1.20,
        .DirtyEscapeEntryM        = 185.0,
        .DirtyEscapeBoundPadM     = 0.65,
        .DirtyEscapeBoundCapM     = 3.25,
        .PressureRefSpeedFloorMps = 18.0,
        .RearPursuerMaxGapM       = 34.0,
        .RearPursuerMaxTimeS      = 0.60,
        .RearQuarterMaxGapM       = 18.0,
        .InlineAheadBlockGapM     = 18.0,
        .DirtyBrakeDraftMin       = 0.25,
        .DirtyBrakeAccelMax       = -3.0,
        .DirtyBrakeFlashMinC      = 110.0,
        .GapIntensityCeilS        = 0.62,
        .GapIntensitySpanS        = 0.48,
        .GapIntensityLo           = 0.35,
        .GapIntensityHi           = 1.35,
        .ActiveDefIntensity       = 0.95,
        .SbsIntensity             = 0.85,
        .DirtyBrakeIntensity      = 0.65,
        .ThermalAmpOnsetC         = 106.0,
        .ThermalAmpSlope          = 0.035,
        .ThermalAmpMax            = 1.75,
        .TargetStressGain         = 0.68,
        .StressRiseGain           = 0.36,
        .CleanAirDwellDecay       = 2.5,
        .CleanAirStressDecay      = 0.35,
        .MistakeMinSpeedMps       = 20.0,
        .BrakeWinDistM            = 85.0,
        .BrakeWinApexLoM          = 12.0,
        .BrakeWinApexHiM          = 165.0,
        .ExitWinApexM             = 24.0,
        .ExitWinExitM             = 55.0,
        .MistakeMaxApexMps        = 48.0,
        .RearHeatAssistGain       = 0.08,
        .StressRollSpan           = 0.14,
        .StressThreshCap          = 0.68,
        .MinValidWideOffM         = 0.20,
        .MistakeDurLoS            = 0.85,
        .MistakeDurHiS            = 1.15,
        .MistakePostPressureKeep  = 0.45,
        .DirtyEscapeFrontFlashPadC = 5.0,
        .DirtyEscapeThermalRecoveryBoostM = 0.14,
        .DirtyEscapeHotTireMgmtGainM = 0.08,
        .CleanAirMetricDenomFloor = 0.20,
        .MistakeExitHesitationRollThresh = 0.45,
        .MistakeExitHesitationRearFlashC = 106.0
    };

    inline ERacePhase ClassifyRacePhase(
        int32 LapCount,
        int32 LapGoal,
        double TotalProgressM,
        const FAITireThermalSnapshot& Thermal,
        const FDriverDNA& DNA)
    {
        const double FlashOnsetC = DNA.ThermalFlashOnsetC();
        const double TreadOnsetC = DNA.ThermalTreadOnsetC();
        if (Thermal.bValid && (Thermal.FrontMaxFlashC > FlashOnsetC + HorCfg.ThermalFlashTriggerPadC
            || Thermal.RearMaxFlashC > FlashOnsetC + HorCfg.ThermalRearTriggerPadC
            || Thermal.FrontMeanTreadC > TreadOnsetC + HorCfg.ThermalTreadTriggerPadC))
        {
            return ERacePhase::ThermalRecovery;
        }
        if (LapCount == 0 && TotalProgressM < HorCfg.Lap1SurvivalEndM)
        {
            return ERacePhase::Lap1Survival;
        }
        if (LapGoal > 0 && LapCount >= LapGoal - 1)
        {
            return ERacePhase::ClosingLapUrgency;
        }
        return ERacePhase::MidRaceSetup;
    }

    // Deterministic splitmix64 hash in [0, 1] seeded strictly by (CarIndex, LapCount, CornerId, Salt).
    // Zero FMath::Rand(), 100% bit-deterministic across repeated runs.
    inline double DeterministicUnitHash(int32 CarIndex, int32 LapCount, int32 CornerId, uint32 Salt)
    {
        uint64 X = uint64(uint32(CarIndex) + 1u) * 0x9E3779B97F4A7C15ULL
            ^ uint64(uint32(LapCount) + 17u) * 0xBF58476D1CE4E5B9ULL
            ^ uint64(uint32(CornerId) + 53u) * 0x94D049BB133111EBULL
            ^ uint64(Salt + 101u) * 0xD6E8FEB86659FD93ULL;
        X = (X ^ (X >> 30)) * 0xBF58476D1CE4E5B9ULL;
        X = (X ^ (X >> 27)) * 0x94D049BB133111EBULL;
        X = X ^ (X >> 31);
        return double(X >> 11) * (1.0 / double(1ULL << 53));
    }
}

FTacticalHorizonPlan FTourAITacticalPlanner::EvaluateHorizon(const FTacticalEvalInput& Input)
{
    FTacticalHorizonPlan Plan;
    Plan.RacePhase = TacticalDetail::ClassifyRacePhase(
        Input.LapCount, Input.LapGoal, Input.TotalProgressM, Input.Thermal, Input.DriverDNA);

    // 0. Step 13 3-Zone Tire Thermal & Wear Coupling (RFC Section 4.4 + Item 352 AI 4.2 Wave 3):
    //    Non-inverted physical stint thermal management:
    //    - L1 sprinters (TireManagement < 0.45, e.g. CHG/APX) push slightly harder on L1 (+0.35% corner pace),
    //      accumulating surface thermal load -> mild physical -0.45%..-0.75% late-stint corner fade on L2/L3
    //      plus earlier overheat fade above FlashOnsetC (118..123 C);
    //    - Tire-masters (TireManagement >= 0.85, e.g. WSP/PRC) conserve slip smoothly on L1 -> hold optimal
    //      85-102 C full grip window (1.000) on L2/L3 without self-throttling at moderate temps!
    //    - Balanced (TireManagement = 0.75) stays strictly neutral 1.000 in optimal grip window (zero solo impact).
    const auto& H = TacticalDetail::HorCfg;
    if (Input.Thermal.bValid)
    {
        using namespace TacticalDetail::TacticalCal;
        const double TireMgmt = FMath::Clamp(Input.DriverDNA.TireManagement, 0.0, 1.0);
        const double FlashOnsetC = Input.DriverDNA.ThermalFlashOnsetC();
        const double TreadOnsetC = Input.DriverDNA.ThermalTreadOnsetC();
        const double PeakFlashC = FMath::Max(Input.Thermal.FrontMaxFlashC, Input.Thermal.RearMaxFlashC);
        const double PeakTreadC = FMath::Max(Input.Thermal.FrontMeanTreadC, Input.Thermal.RearMeanTreadC);
        const double MinTreadC = FMath::Min(Input.Thermal.FrontMeanTreadC, Input.Thermal.RearMeanTreadC);
        const double MinGripScale = FMath::Min(Input.Thermal.FrontGripScale, Input.Thermal.RearGripScale);
        const double MaxWear = FMath::Max(Input.Thermal.FrontWear, Input.Thermal.RearWear);

        const double OverheatFlashFrac = FMath::Clamp((PeakFlashC - FlashOnsetC) / H.OverheatFlashSpanC, 0.0, 1.0);
        const double OverheatTreadFrac = FMath::Clamp((PeakTreadC - TreadOnsetC) / H.OverheatTreadSpanC, 0.0, 1.0);
        const double ColdTireFrac = FMath::Clamp((H.ColdTreadOnsetC - MinTreadC) / H.ColdTreadSpanC, 0.0, 1.0);
        const double GripDeficit = FMath::Clamp(1.0 - MinGripScale, 0.0, H.GripDeficitCap);
        const double WearFrac = FMath::Clamp(MaxWear, 0.0, 1.0);

        const double UrgencyRelax = (Plan.RacePhase == ERacePhase::ClosingLapUrgency) ? H.UrgencyRelaxScale : 1.0;
        const double FadeSensitivity = FMath::Lerp(Cfg.ThermalFadeSensSprinter, Cfg.ThermalFadeSensMaster, TireMgmt) * UrgencyRelax;

        const double SprinterW = (TireMgmt < Cfg.SprinterTireMgmtCeiling)
            ? FMath::Clamp((Cfg.SprinterTireMgmtCeiling - TireMgmt) / (Cfg.SprinterTireMgmtCeiling - Cfg.SprinterTireMgmtFull), H.SprinterWeightFloor, 1.0)
            : 0.0;
        const double TireMasterW = (TireMgmt >= Cfg.TireMasterMinMgmt)
            ? FMath::Clamp((TireMgmt - Cfg.TireMasterMinMgmt) / FMath::Max(0.01, Cfg.TireMasterFullMgmt - Cfg.TireMasterMinMgmt), H.TireMasterWeightFloor, 1.0)
            : 0.0;
        const double WarmLoadW = SmoothStepRange(Cfg.SprinterLateFadeTreadOnC, Cfg.SprinterLateFadeTreadFullC, PeakTreadC);
        double StintThermalPaceDelta = 0.0;
        double StintThermalGripTrim = 0.0;
        if (Input.LapCount == 0)
        {
            if (SprinterW > 0.0 && OverheatFlashFrac <= 0.05 && ColdTireFrac <= PhysConst.Quarter)
            {
                StintThermalPaceDelta = +Cfg.SprinterL1CornerPaceBoost * SprinterW;
            }
            else if (TireMasterW > 0.0)
            {
                StintThermalPaceDelta = -Cfg.TireMasterL1ConserveTrim * TireMasterW;
                StintThermalGripTrim = H.TireMasterL1GripTrim * TireMasterW;
            }
        }
        else if (SprinterW > 0.0 && WarmLoadW > 0.0)
        {
            const double LateFadeBase = (Input.LapCount >= 2) ? Cfg.SprinterLateFadeL3Trim : Cfg.SprinterLateFadeL2Trim;
            StintThermalPaceDelta = -LateFadeBase * SprinterW * WarmLoadW;
            StintThermalGripTrim = LateFadeBase * SprinterW * WarmLoadW;
        }

        Plan.ThermalGripConservatism = FMath::Clamp(
            1.0 - (H.GripTrimFlash * OverheatFlashFrac * FadeSensitivity
                + H.GripTrimTread * OverheatTreadFrac * FadeSensitivity
                + H.GripTrimCold * ColdTireFrac
                + H.GripTrimWear * WearFrac
                + H.GripTrimDeficit * GripDeficit
                + StintThermalGripTrim),
            H.GripConservMin, 1.0);
        Plan.ThermalPaceScale = FMath::Clamp(
            1.0 + StintThermalPaceDelta
                - (H.PaceTrimFlash * OverheatFlashFrac * FadeSensitivity
                + H.PaceTrimTread * OverheatTreadFrac * FadeSensitivity
                + H.PaceTrimCold * ColdTireFrac
                + H.PaceTrimWear * WearFrac
                + H.PaceTrimDeficit * GripDeficit),
            Cfg.ThermalPaceScaleMin, Cfg.ThermalPaceScaleMax);
        Plan.ThermalRearExitRisk = FMath::Clamp((Input.Thermal.RearMaxFlashC - H.RearExitFlashOnsetC) / H.RearExitFlashSpanC, 0.0, 1.0);
    }

    switch (Plan.RacePhase)
    {
    case ERacePhase::Lap1Survival:
        Plan.MinPassUtilityThreshold = H.PhaseLap1PassThresh;
        Plan.SideBySideExtraClearanceM = H.PhaseLap1SbsExtraM;
        Plan.DefenseAssertivenessScale = H.PhaseLap1DefScale;
        break;
    case ERacePhase::ClosingLapUrgency:
        Plan.MinPassUtilityThreshold = H.PhaseClosePassThresh;
        Plan.SideBySideExtraClearanceM = 0.0;
        Plan.DefenseAssertivenessScale = H.PhaseCloseDefScale;
        break;
    case ERacePhase::ThermalRecovery:
        Plan.MinPassUtilityThreshold = H.PhaseThermPassThresh;
        Plan.SideBySideExtraClearanceM = H.PhaseThermSbsExtraM;
        Plan.DefenseAssertivenessScale = H.PhaseThermDefScale;
        break;
    case ERacePhase::MidRaceSetup:
    default:
        Plan.MinPassUtilityThreshold = H.PhaseMidPassThresh;
        Plan.SideBySideExtraClearanceM = 0.0;
        Plan.DefenseAssertivenessScale = 1.0;
        break;
    }

    const double HorizonM = FMath::Clamp(H.HorizonMinM + (Input.Ego.SpeedMps - H.HorizonBaseSpeedMps) * H.HorizonSpeedGainS, H.HorizonMinM, H.HorizonMaxM);
    const bool bHasTopo = Input.TrackPreview && Input.TrackPreview->HasTopology()
        && Input.TrackPreview->Topology->IsValid();

    if (bHasTopo)
    {
        Plan.NumCorners = Input.TrackPreview->Topology->QueryHorizon(
            Input.Ego.StationM, HorizonM, Plan.Corners);
    }
    else
    {
        // Synthetic fallback corner when unit tests call EvaluateRacecraft without a full circuit graph.
        const double AbsK = FMath::Abs(Input.UpcomingSignedCurvInvM);
        FHorizonCornerRef& C0 = Plan.Corners[0];
        C0.CornerId = 0;
        C0.TurnSign = (AbsK > 0.0012) ? (Input.UpcomingSignedCurvInvM > 0.0 ? +1 : -1) : 0;
        C0.DistToBrakeM = (AbsK > 0.0025) ? 40.0 : 180.0;
        C0.DistToEntryM = (AbsK > 0.0025) ? 65.0 : 240.0;
        C0.DistToApexM = (AbsK > 0.0025) ? 95.0 : 280.0;
        C0.DistToExitM = C0.DistToApexM + 45.0;
        C0.PeakAeroLatG = (Input.Ego.SpeedMps * Input.Ego.SpeedMps * AbsK) / 9.81;
        C0.MinApexSpeedMps = (AbsK > 0.012) ? 26.0 : ((AbsK > 0.005) ? 40.0 : 62.0);
        C0.MinRoadWidthM = Input.SafeHalfWidthM * 2.0 + 4.0;
        C0.MinUsableWidthM = FMath::Max(0.0, C0.MinRoadWidthM - 4.0);
        C0.OvertakeScore = (C0.PeakAeroLatG > 1.30 && C0.MinApexSpeedMps > 46.0) ? 0.15 : 0.65;
        C0.ExitLeverageScore = (AbsK > 0.010) ? 0.55 : 0.25;
        C0.BrakingEnergyJPerKg = (C0.MinApexSpeedMps < Input.Ego.SpeedMps)
            ? 0.5 * (Input.Ego.SpeedMps * Input.Ego.SpeedMps - C0.MinApexSpeedMps * C0.MinApexSpeedMps) : 0.0;
        C0.bIsHighSpeedAeroSweeper = (Input.Ego.SpeedMps > 46.0 && AbsK > 0.0040 && AbsK < 0.012 && C0.PeakAeroLatG > 1.25);
        C0.bIsHairpinOrChicane = (Input.MidCurvAbs > 0.015);
        C0.bValid = true;
        Plan.NumCorners = 1;
    }

    const FHorizonCornerRef* C0 = (Plan.NumCorners >= 1 && Plan.Corners[0].bValid) ? &Plan.Corners[0] : nullptr;
    const FHorizonCornerRef* C1 = (Plan.NumCorners >= 2 && Plan.Corners[1].bValid) ? &Plan.Corners[1] : nullptr;

    if (C0)
    {
        Plan.ActiveCornerId = C0->CornerId;
        Plan.InsideSign = C0->TurnSign;
        Plan.bOppositeSignLinkedHandover = (C0->GapToNextCornerM < H.LinkedHandoverGapM && C0->NextCornerSign == -C0->TurnSign)
            || (C1 && C1->TurnSign == -C0->TurnSign && C0->GapToNextCornerM < H.LinkedHandoverGapM);

        Plan.bTightHairpinAhead = (C0->bIsHairpinOrChicane && C0->DistToEntryM <= H.TightHairpinEntryM)
            || (Input.MidCurvAbs > H.TightHairpinMidCurv);
    }

    bool bVerticalCrestUnload = false;
    bool bInHighSpeedAeroCommitment = false;
    if (Input.TrackPreview && Input.TrackPreview->HasSamples())
    {
        using namespace TacticalDetail::TacticalCal;
        double MinRefVForward = PhysConst.LargeSpeedMps;
        double MinRefAccForward = PhysConst.LargeScalar;
        double PeakAeroLatG = 0.0;
        double PeakCrestUnloadG = 0.0;
        double MinVertCurvInvM = 0.0;

        for (double DistM = Cfg.CrestPreviewBackM; DistM <= Cfg.CrestPreviewAheadM + 0.5; DistM += Cfg.SweeperPreviewStepM)
        {
            const double SampleS = Input.Ego.StationM + DistM;
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = PhysConst.DefaultTrackHalfWidthM, RAcc = 0.0, RVertK = 0.0;
            FTourAISpatialField::SampleTrackPreview(
                *Input.TrackPreview, SampleS, RV, RK, RLat, RHw, RAcc, &RVertK);

            if (DistM >= 0.0 && DistM <= Cfg.SweeperLocalBrakeCheckM + 0.5)
            {
                MinRefVForward = FMath::Min(MinRefVForward, RV);
                MinRefAccForward = FMath::Min(MinRefAccForward, RAcc);
            }
            if (DistM >= Cfg.SweeperPreviewBackM && DistM <= Cfg.SweeperPreviewAheadM)
            {
                double DummyV = 0.0, DummyK = 0.0, LatMinus = 0.0, LatPlus = 0.0, DummyHw = PhysConst.DefaultTrackHalfWidthM, DummyAcc = 0.0;
                FTourAISpatialField::SampleTrackPreview(
                    *Input.TrackPreview, SampleS - Cfg.RoadCurvFiniteDiffStepM, DummyV, DummyK, LatMinus, DummyHw, DummyAcc);
                FTourAISpatialField::SampleTrackPreview(
                    *Input.TrackPreview, SampleS + Cfg.RoadCurvFiniteDiffStepM, DummyV, DummyK, LatPlus, DummyHw, DummyAcc);
                const double PlanSecondDerivInvM = (LatPlus - 2.0 * RLat + LatMinus)
                    / (Cfg.RoadCurvFiniteDiffStepM * Cfg.RoadCurvFiniteDiffStepM);
                const double RoadCurvInvM = RK - PlanSecondDerivInvM;
                const double EffAbsK = FMath::Max(FMath::Abs(RK), FMath::Abs(RoadCurvInvM));
                const double AeroLatG = (RV * RV * EffAbsK) / Cfg.GravityMps2;
                PeakAeroLatG = FMath::Max(PeakAeroLatG, AeroLatG);
            }
            if (RVertK < 0.0)
            {
                MinVertCurvInvM = FMath::Min(MinVertCurvInvM, RVertK);
                const double UnloadSpeedMps = FMath::Max(RV, Input.Ego.SpeedMps);
                const double UnloadG = (UnloadSpeedMps * UnloadSpeedMps * (-RVertK)) / Cfg.GravityMps2;
                PeakCrestUnloadG = FMath::Max(PeakCrestUnloadG, UnloadG);
            }
        }

        const bool bAeroSweeperSpan = (Input.Ego.SpeedMps > Cfg.SweeperMinEgoSpeedMps)
            && (PeakAeroLatG > Cfg.SweeperPeakAeroLatG)
            && (MinRefVForward > Cfg.SweeperMinRefSpeedMps)
            && (MinRefAccForward > Cfg.SweeperMinRefAccelMps2);
        bVerticalCrestUnload = (Input.Ego.SpeedMps > Cfg.CrestMinEgoSpeedMps)
            && (MinRefVForward > Cfg.SweeperMinRefSpeedMps)
            && (MinRefAccForward > Cfg.SweeperMinRefAccelMps2)
            && ((PeakCrestUnloadG > Cfg.CrestUnloadThresholdG) || (MinVertCurvInvM < Cfg.CrestUnloadVertCurvFloorInvM));
        bInHighSpeedAeroCommitment = bAeroSweeperSpan || bVerticalCrestUnload;
    }

    bool bRapidHighGEsses = false;
    bool bTopoFallbackSweeper = false;
    if (C0)
    {
        const bool bC0AeroSweep = C0->bIsHighSpeedAeroSweeper && C0->DistToEntryM <= H.SweeperC0EntryM;
        const bool bC1AeroSweep = C1 && C1->bIsHighSpeedAeroSweeper && C1->DistToEntryM <= H.SweeperC1EntryM
            && C0->MinApexSpeedMps > H.SweeperFastApexMps;
        bRapidHighGEsses = C0->bIsLinkedComplex
            && (C0->OvertakeScore < H.EssesMaxPassScore)
            && (C0->PeakAeroLatG >= H.EssesMinLatG)
            && (C0->MinApexSpeedMps >= H.EssesMinSpeedMps)
            && (C0->DistToEntryM <= H.EssesMaxEntryM)
            && (Input.Ego.SpeedMps > H.EssesMinSpeedMps);
        bTopoFallbackSweeper = (bC0AeroSweep || bC1AeroSweep) && (Input.Ego.SpeedMps > H.SweeperFallbackSpeedMps);
    }
    Plan.bHighSpeedSweeperAhead = bInHighSpeedAeroCommitment || bRapidHighGEsses || bTopoFallbackSweeper;

    {
        using namespace TacticalDetail::TacticalCal;
        double WetPullOutScale = 1.0;
        if (Input.TrackPreview && Input.TrackPreview->WetnessField.IsWetActive())
        {
            const double MeanWet = FMath::Clamp(Input.TrackPreview->WetnessField.MeanTrackWetness, 0.0, 1.0);
            const FAIVehicleCapabilityView& Cap = Input.TrackPreview->VehicleCapability;
            const double DryMu = (Cap.bValid && Cap.DryMuBaseline > 0.2) ? Cap.DryMuBaseline : 1.58;
            const double WetMu = (Cap.bValid && Cap.WetMuBaseline > 0.2) ? Cap.WetMuBaseline : 0.78;
            const double EffMuRatio = WetGripCal::ComputeCompoundSurfaceMuRatio(MeanWet, DryMu, WetMu);
            // Extended braking distances in wet require slightly earlier pull-out before wet brake point.
            WetPullOutScale = 1.0 / FMath::Clamp(FMath::Sqrt(EffMuRatio), 0.72, 1.0);
        }
        Plan.PullOutDistBeforeBrakeM = FMath::Clamp(
            (Input.Ego.SpeedMps * Cfg.PullOutTimeBeforeBrakeS + Cfg.PullOutBaseBufferM) * WetPullOutScale,
            Cfg.PullOutDistMinM, Cfg.PullOutDistMaxM * WetPullOutScale);
    }

    const FNeighborPrediction* Ahead = (Input.SpatialField && Input.SpatialField->ClosestAheadIdx != INDEX_NONE)
        ? &Input.SpatialField->Neighbors[Input.SpatialField->ClosestAheadIdx] : nullptr;

    if (Ahead && C0)
    {
        const double CombinedHalfW = Input.Ego.HalfWidthM + Ahead->HalfWidthM;
        const int32 InsideSign = Plan.InsideSign;

        if (InsideSign != 0)
        {
            const double LeadLatM = Input.Ego.LateralM + Ahead->InitialDnM;
            const double DistToInsideEdgeM = (InsideSign > 0)
                ? (Input.SafeHalfWidthM - LeadLatM)
                : (LeadLatM - (-Input.SafeHalfWidthM));
            const bool bLeadMovingInside = (Ahead->LateralVelMps * InsideSign) > H.LeadMoveInsideVelMps;
            const double MinInsideRoomNeededM = CombinedHalfW + H.LeadMinInsideRoomPadM;
            const double LeadInsideOffsetFromPlanM = (LeadLatM - Input.PlannedLineLatM) * InsideSign;

            const bool bBeforeTurnIn = (C0->DistToEntryM > H.LeadBeforeTurnEntryM) || (C0->DistToApexM > H.LeadBeforeTurnApexM);
            Plan.bLeadDefendingInside = bBeforeTurnIn
                && ((LeadInsideOffsetFromPlanM >= H.LeadDefOffPlanLoM && DistToInsideEdgeM < MinInsideRoomNeededM + H.LeadDefInsideRoomPadM)
                    || (LeadInsideOffsetFromPlanM >= H.LeadDefOffPlanHiM)
                    || (DistToInsideEdgeM < CombinedHalfW + H.LeadDefEdgePadM && (LeadLatM * InsideSign) > H.LeadDefEdgeLatFloorM)
                    || (DistToInsideEdgeM < H.LeadDefTightEdgeM && LeadInsideOffsetFromPlanM >= H.LeadDefTightPlanM && bLeadMovingInside));
            Plan.bLeadInsideOpen = (DistToInsideEdgeM >= MinInsideRoomNeededM) && !bLeadMovingInside;
        }

        const double Draft = Input.SpatialField->Wake.DraftFactor;
        const double PotentialTowDraft = FTourAISpatialField::ComputeWakeFactor(
            Ahead->InitialBumperGapM, 0.0, Input.Ego.SpeedMps, Ahead->HalfWidthM);
        {
            using namespace TacticalDetail::TacticalCal;
            const double ClosingMps = Input.Ego.SpeedMps - Ahead->SpeedMps;
            const bool bCloseSlingshotRelease = (Ahead->InitialBumperGapM <= Cfg.TowStayFastCloseGapM)
                && (ClosingMps >= Cfg.TowStayFastCloseMps);
            const bool bOnStraightBeforeBrake = (C0->DistToBrakeM > Plan.PullOutDistBeforeBrakeM + Cfg.PullOutWindowMarginM)
                && (Input.NearCurvAbs < H.StraightNearCurvMax);
            if (bOnStraightBeforeBrake && PotentialTowDraft >= H.PotentialTowDraftMin
                && Ahead->InitialBumperGapM > Cfg.TowStayMinGapM && Ahead->InitialBumperGapM < Cfg.TowStayMaxGapM
                && !bCloseSlingshotRelease
                && ClosingMps < Cfg.TowStayMaxClosingMps)
            {
                Plan.bStayInTowBeforePullOut = true;
            }
            Plan.bInPullOutWindow = (C0->DistToBrakeM <= Plan.PullOutDistBeforeBrakeM + Cfg.PullOutWindowMarginM && C0->DistToBrakeM > H.PullOutBehindPastM)
                || (Ahead->InitialBumperGapM <= Cfg.TowStayMinGapM)
                || bCloseSlingshotRelease
                || (ClosingMps >= Cfg.TowStayMaxClosingMps && Ahead->InitialBumperGapM <= H.PullOutCloseGapM);
        }

        const bool bNextCornerGoodPass = (C1 && C1->OvertakeScore >= H.NextCornerGoodPass);
        const bool bLowOrCoveredEntry = Plan.bLeadDefendingInside
            || (C0->OvertakeScore < H.LowEntryPassThresh)
            || (Plan.RacePhase == ERacePhase::Lap1Survival && C0->bIsHairpinOrChicane);
        if (C0->ExitLeverageScore >= H.ExitSetupMinLev && bLowOrCoveredEntry
            && C0->DistToEntryM <= H.ExitSetupEntryM && C0->DistToExitM > H.ExitSetupExitM)
        {
            Plan.bPreferExitSetupOverDive = true;
        }
        else if (C0->ExitLeverageScore >= H.ExitSetupHighLev && bNextCornerGoodPass && Plan.bLeadDefendingInside
            && C0->DistToEntryM <= H.ExitSetupHighEntryM)
        {
            Plan.bPreferExitSetupOverDive = true;
        }

        const double TrailTimeGapS = Ahead->InitialBumperGapM / FMath::Max(H.VLineMinSpeedRefMps, Input.Ego.SpeedMps);
        const bool bNoSideCarNow = (Input.SpatialField->ClosestSideIdx == INDEX_NONE);
        const bool bTightChicaneEntry = C0->bIsHairpinOrChicane && (C0->GapToNextCornerM < 55.0)
            && (C0->NextCornerSign == -C0->TurnSign);
        const bool bProactiveVLineWindow = (Input.LapCount >= 1)
            && (Plan.RacePhase != ERacePhase::Lap1Survival)
            && bNoSideCarNow
            && !Plan.bHighSpeedSweeperAhead
            && !bVerticalCrestUnload
            && !bTightChicaneEntry
            && (Plan.InsideSign != 0)
            && (C0->ExitLeverageScore >= H.VLineMinLeverage)
            && (C0->MinApexSpeedMps <= H.VLineMaxApexMps)
            && (C0->DistToEntryM <= H.VLineMaxEntryM)
            && (C0->DistToExitM > H.VLineMinExitM)
            && (Ahead->InitialBumperGapM >= H.VLineMinGapM)
            && (TrailTimeGapS >= H.VLineMinTimeGapS && TrailTimeGapS <= H.VLineMaxTimeGapS);
        if (bProactiveVLineWindow)
        {
            const int32 VOutsideSign = -Plan.InsideSign;
            const double LeverageFrac = SmoothStepRange(H.VLineMinLeverage, H.VLineLevHi, C0->ExitLeverageScore);
            const double StyleBias = FMath::Clamp(0.5 * (Input.DriverDNA.LineStyleVU + 1.0), 0.0, 1.0);
            const double DesiredVOffsetM = FMath::Clamp(H.VLineOffBaseM + H.VLineOffLevGainM * LeverageFrac + H.VLineOffStyleGainM * StyleBias, H.VLineOffMinM, H.VLineOffMaxM);
            const double SafeVBoundM = FMath::Max(1.0, Input.SafeHalfWidthM - H.VLineSafeEdgePadM);
            const double TargetVLatM = FMath::Clamp(
                Input.PlannedLineLatM + double(VOutsideSign) * DesiredVOffsetM, -SafeVBoundM, SafeVBoundM);
            const double ActualVOffM = TargetVLatM - Input.PlannedLineLatM;
            if (FMath::Abs(ActualVOffM) >= H.VLineMinActualOffM)
            {
                Plan.ProactiveVLineOffsetM = ActualVOffM;
                Plan.ProactiveVLineExitStraightM = C0->FollowingStraightM;
                Plan.bProactiveVLineSetupActive = true;
            }
        }

        const double TireMgmt = FMath::Clamp(Input.DriverDNA.TireManagement, 0.0, 1.0);
        const bool bFrontHeating = Input.Thermal.bValid
            && (Input.Thermal.FrontMaxFlashC > Input.DriverDNA.ThermalFlashOnsetC() - H.DirtyEscapeFrontFlashPadC
                || Input.Thermal.FrontMeanTreadC > Input.DriverDNA.ThermalTreadOnsetC() - 2.0);
        const double MinDraftForEscape = (bFrontHeating || TireMgmt >= PhysConst.ThreeQuarter) ? H.DirtyEscapeHotDraftMin : H.DirtyEscapeCoolDraftMin;
        const bool bInDirtyAirWindow = (Plan.RacePhase != ERacePhase::Lap1Survival)
            && !bVerticalCrestUnload
            && (Ahead->InitialBumperGapM >= H.DirtyEscapeMinGapM && Ahead->InitialBumperGapM <= (bFrontHeating ? H.DirtyEscapeHotGapMaxM : H.DirtyEscapeCoolGapMaxM))
            && (Draft >= MinDraftForEscape)
            && (Input.Ego.SpeedMps >= (bFrontHeating ? H.DirtyEscapeHotSpeedMps : H.DirtyEscapeCoolSpeedMps))
            && (Input.MidCurvAbs < H.DirtyEscapeMidCurvMax)
            && (C0->MinApexSpeedMps >= (bFrontHeating ? H.DirtyEscapeHotApexMps : H.DirtyEscapeCoolApexMps))
            && (Plan.bHighSpeedSweeperAhead || (C0->PeakAeroLatG >= (bFrontHeating ? H.DirtyEscapeHotLatG : H.DirtyEscapeCoolLatG) && C0->DistToEntryM <= H.DirtyEscapeEntryM));
        if (bInDirtyAirWindow)
        {
            using namespace TacticalDetail::TacticalCal;
            const double ThermalBoostM = (Plan.RacePhase == ERacePhase::ThermalRecovery)
                ? H.DirtyEscapeThermalRecoveryBoostM : (bFrontHeating ? (0.06 + H.DirtyEscapeHotTireMgmtGainM * TireMgmt) : (0.04 * TireMgmt));
            const double UpperBoundMagM = (bFrontHeating || Plan.RacePhase == ERacePhase::ThermalRecovery)
                ? Cfg.CleanAirMaxOffsetM : Cfg.CleanAirCoolMaxOffsetM;
            const double DesiredMagM = FMath::Clamp(
                Cfg.CleanAirMinOffsetM + Cfg.CleanAirDraftOffsetGainM * Draft + ThermalBoostM,
                Cfg.CleanAirMinOffsetM, UpperBoundMagM);
            const double EscapeBoundM = FMath::Min(Input.SafeHalfWidthM - H.DirtyEscapeBoundPadM, H.DirtyEscapeBoundCapM);

            auto EvaluateCleanAirSign = [&](int32 Sign, double& OutActualOffsetM, double& OutMaxCurvRatio) -> bool
            {
                const double CandLatM = FMath::Clamp(
                    Input.PlannedLineLatM + double(Sign) * DesiredMagM, -EscapeBoundM, EscapeBoundM);
                OutActualOffsetM = CandLatM - Input.PlannedLineLatM;
                if (FMath::Abs(OutActualOffsetM) < Cfg.CleanAirMinOffsetM)
                {
                    OutMaxCurvRatio = PhysConst.LargeScalar;
                    return false;
                }
                double WorstRatio = 1.0;
                if (Input.TrackPreview && Input.TrackPreview->HasSamples())
                {
                    for (double DistM = 0.0; DistM <= Cfg.CleanAirCurvCheckSpanM + 0.5; DistM += Cfg.CleanAirCurvCheckStepM)
                    {
                        double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = PhysConst.DefaultTrackHalfWidthM, RAcc = 0.0;
                        FTourAISpatialField::SampleTrackPreview(
                            *Input.TrackPreview, Input.Ego.StationM + DistM, RV, RK, RLat, RHw, RAcc);
                        const double AbsK = FMath::Abs(RK);
                        if (AbsK > Cfg.CleanAirStraightCurvInvM)
                        {
                            const bool bInside = (RK * OutActualOffsetM) > 0.0;
                            const double Ratio = bInside
                                ? (1.0 / FMath::Max(H.CleanAirMetricDenomFloor, 1.0 - AbsK * FMath::Abs(OutActualOffsetM)))
                                : (1.0 / (1.0 + AbsK * FMath::Abs(OutActualOffsetM)));
                            WorstRatio = FMath::Max(WorstRatio, Ratio);
                        }
                    }
                }
                else if (C0 && C0->TurnSign != 0 && FMath::Abs(Input.UpcomingSignedCurvInvM) > Cfg.CleanAirStraightCurvInvM)
                {
                    const bool bInside = (C0->TurnSign * Sign) > 0;
                    const double AbsK = FMath::Abs(Input.UpcomingSignedCurvInvM);
                    WorstRatio = bInside
                        ? (1.0 / FMath::Max(H.CleanAirMetricDenomFloor, 1.0 - AbsK * FMath::Abs(OutActualOffsetM)))
                        : (1.0 / (1.0 + AbsK * FMath::Abs(OutActualOffsetM)));
                }
                OutMaxCurvRatio = WorstRatio;
                return WorstRatio <= Cfg.CleanAirMaxCurvRatio;
            };

            const double LeadLatM = Input.Ego.LateralM + Ahead->InitialDnM;
            int32 PreferredSign = (Plan.InsideSign != 0)
                ? -Plan.InsideSign
                : ((LeadLatM >= Input.PlannedLineLatM) ? -1 : +1);
            double PrefOffM = 0.0, PrefRatio = PhysConst.LargeScalar;
            double AltOffM = 0.0, AltRatio = PhysConst.LargeScalar;
            const bool bPrefSafe = EvaluateCleanAirSign(PreferredSign, PrefOffM, PrefRatio);
            const bool bAltSafe = EvaluateCleanAirSign(-PreferredSign, AltOffM, AltRatio);

            double ChosenOffM = 0.0;
            if (bPrefSafe && (!bAltSafe || PrefRatio <= AltRatio + 0.005))
            {
                ChosenOffM = PrefOffM;
            }
            else if (bAltSafe)
            {
                ChosenOffM = AltOffM;
            }

            if (FMath::Abs(ChosenOffM) >= Cfg.CleanAirMinOffsetM)
            {
                Plan.DirtyAirEscapeOffsetM = ChosenOffM;
                Plan.bDirtyAirEscapeActive = true;
            }
        }
    }

    return Plan;
}

FPressureMistakeOutput FTourAITacticalPlanner::UpdatePressureAndMistakes(
    const FPressureEvalInput& Input,
    FPressureMistakeState& State)
{
    const auto& H = TacticalDetail::HorCfg;
    FPressureMistakeOutput Out;
    const double SafeDt = FMath::Max(1.e-4, Input.Dt);
    State.MistakeCooldownS = FMath::Max(0.0, State.MistakeCooldownS - SafeDt);

    double CloseRearGapS = PhysConst.LargeTimeS;
    double RearThreatLatM = Input.Ego.LateralM;
    bool bHasClosePursuer = false;
    bool bCloseCarInlineAhead = false;
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        const double RefSpeedMps = FMath::Max(H.PressureRefSpeedFloorMps, Input.Ego.SpeedMps);
        if (Field.ClosestBehindIdx != INDEX_NONE)
        {
            const FNeighborPrediction& Behind = Field.Neighbors[Field.ClosestBehindIdx];
            if (Behind.InitialBumperGapM >= 0.0 && Behind.InitialBumperGapM <= H.RearPursuerMaxGapM)
            {
                CloseRearGapS = Behind.InitialBumperGapM / RefSpeedMps;
                if (CloseRearGapS < H.RearPursuerMaxTimeS)
                {
                    bHasClosePursuer = true;
                    RearThreatLatM = Input.Ego.LateralM + Behind.InitialDnM;
                }
            }
        }
        for (int32 RearIdx : { Field.ClosestRearLeftIdx, Field.ClosestRearRightIdx })
        {
            if (RearIdx == INDEX_NONE) continue;
            const FNeighborPrediction& Rq = Field.Neighbors[RearIdx];
            if (Rq.InitialBumperGapM >= 0.0 && Rq.InitialBumperGapM <= H.RearQuarterMaxGapM)
            {
                const double GapS = Rq.InitialBumperGapM / RefSpeedMps;
                if (GapS < H.RearPursuerMaxTimeS)
                {
                    bHasClosePursuer = true;
                    CloseRearGapS = FMath::Min(CloseRearGapS, GapS);
                    RearThreatLatM = Input.Ego.LateralM + Rq.InitialDnM;
                }
            }
        }
        if (Field.ClosestInlineAheadIdx != INDEX_NONE)
        {
            const FNeighborPrediction& Ahead = Field.Neighbors[Field.ClosestInlineAheadIdx];
            if (Ahead.InitialBumperGapM < H.InlineAheadBlockGapM)
            {
                bCloseCarInlineAhead = true;
            }
        }
    }

    const double LiveDraft = Input.SpatialField ? Input.SpatialField->Wake.DraftFactor : 0.0;
    const double PeakFlashC = Input.Thermal.bValid
        ? FMath::Max(Input.Thermal.FrontMaxFlashC, Input.Thermal.RearMaxFlashC) : PhysConst.AmbientTreadTempC;
    const double RearFlashC = Input.Thermal.bValid ? Input.Thermal.RearMaxFlashC : PhysConst.AmbientTreadTempC;
    const bool bDirtyAirThermalBraking = (LiveDraft >= H.DirtyBrakeDraftMin) && (Input.Ego.AccelMps2 < H.DirtyBrakeAccelMax) && (PeakFlashC > H.DirtyBrakeFlashMinC);

    const bool bUnderGenuinePressure = bHasClosePursuer || Input.bSideBySide || Input.bActiveDefense || bDirtyAirThermalBraking;
    Out.bUnderGenuinePressure = bUnderGenuinePressure;

    if (bUnderGenuinePressure)
    {
        State.SustainedPressureS += SafeDt;
        const double Vulnerability = Input.DriverDNA.PressureVulnerability();
        const double GapIntensity = bHasClosePursuer
            ? FMath::Clamp((H.GapIntensityCeilS - CloseRearGapS) / H.GapIntensitySpanS, H.GapIntensityLo, H.GapIntensityHi)
            : (Input.bActiveDefense ? H.ActiveDefIntensity : (Input.bSideBySide ? H.SbsIntensity : H.DirtyBrakeIntensity));
        const double ThermalAmp = (PeakFlashC > H.ThermalAmpOnsetC)
            ? FMath::Clamp(1.0 + H.ThermalAmpSlope * (PeakFlashC - H.ThermalAmpOnsetC), 1.0, H.ThermalAmpMax) : 1.0;
        const double TargetStress = FMath::Clamp(H.TargetStressGain * Vulnerability * GapIntensity * ThermalAmp, 0.0, 1.0);
        const double RiseRate = H.StressRiseGain * Vulnerability * ThermalAmp;
        State.PressureLevel = FMath::FInterpTo(State.PressureLevel, FMath::Max(State.PressureLevel, TargetStress), SafeDt, RiseRate);
    }
    else
    {
        State.SustainedPressureS = FMath::Max(0.0, State.SustainedPressureS - SafeDt * H.CleanAirDwellDecay);
        State.PressureLevel = FMath::FInterpTo(State.PressureLevel, 0.0, SafeDt, H.CleanAirStressDecay);
    }
    State.PeakPressureLevel = FMath::Max(State.PeakPressureLevel, State.PressureLevel);

    using namespace TacticalDetail::TacticalCal;
    bool bDeadAsternBehind = false;
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        for (int32 RearIdx : { Field.ClosestBehindIdx, Field.ClosestRearLeftIdx, Field.ClosestRearRightIdx })
        {
            if (RearIdx == INDEX_NONE) continue;
            const FNeighborPrediction& Behind = Field.Neighbors[RearIdx];
            if (Behind.InitialBumperGapM < Cfg.PressureDeadAsternGapM
                && FMath::Abs(Behind.InitialDnM) < (Input.Ego.HalfWidthM + Behind.HalfWidthM + Cfg.PressureDeadAsternLatPadM))
            {
                bDeadAsternBehind = true;
                break;
            }
        }
    }
    if (State.MistakeTimerS > 0.0)
    {
        State.MistakeTimerS = FMath::Max(0.0, State.MistakeTimerS - SafeDt);
        if (bDeadAsternBehind)
        {
            State.BrakeDelayBiasM = 0.0;
            State.ExitThrottleScale = 1.0;
            if (FMath::Abs(State.ApexWideOffsetM) < 1.e-4)
            {
                State.MistakeTimerS = 0.0;
            }
        }
        if (Input.bSideBySide || bCloseCarInlineAhead || State.MistakeTimerS <= 0.0)
        {
            State.MistakeTimerS = 0.0;
            State.ActiveMistakeFlavor = 0;
            State.BrakeDelayBiasM = 0.0;
            State.ApexWideOffsetM = 0.0;
            State.ExitThrottleScale = 1.0;
        }
    }

    const FHorizonCornerRef* C0 = (Input.Horizon && Input.Horizon->NumCorners > 0 && Input.Horizon->Corners[0].bValid)
        ? &Input.Horizon->Corners[0] : nullptr;
    const bool bInStandingStartFunnel = (Input.Horizon != nullptr)
        && (Input.Horizon->RacePhase == ERacePhase::Lap1Survival);
    const double TriggerThreshold = Input.bHighDifficulty ? Cfg.PressureTriggerThresholdHigh : Cfg.PressureTriggerThresholdNonHigh;
    const double MinSustainedS = Input.bHighDifficulty ? Cfg.PressureMinSustainedHighS : Cfg.PressureMinSustainedNonHighS;

    if (bUnderGenuinePressure
        && !bInStandingStartFunnel
        && !Input.bSideBySide
        && !bCloseCarInlineAhead
        && State.MistakeTimerS <= 0.0
        && State.MistakeCooldownS <= 0.0
        && State.PressureLevel >= TriggerThreshold
        && State.SustainedPressureS >= MinSustainedS
        && Input.Ego.SpeedMps > H.MistakeMinSpeedMps
        && C0 != nullptr
        && !C0->bIsHighSpeedAeroSweeper)
    {
        const bool bInBrakeEntryWindow = ((C0->DistToBrakeM <= H.BrakeWinDistM) || (C0->DistToApexM > H.BrakeWinApexLoM && C0->DistToApexM <= H.BrakeWinApexHiM))
            && (C0->MinApexSpeedMps < H.MistakeMaxApexMps);
        const bool bInCornerExitWindow = (C0->DistToApexM <= H.ExitWinApexM || C0->DistToExitM <= H.ExitWinExitM)
            && (C0->MinApexSpeedMps < H.MistakeMaxApexMps);
        if ((bInBrakeEntryWindow || bInCornerExitWindow) && C0->CornerId != State.ActiveMistakeCornerId)
        {
            const double Roll = TacticalDetail::DeterministicUnitHash(
                Input.Ego.CarIndex, Input.LapCount, C0->CornerId, uint32(Input.DriverDNA.Archetype) + 7u);
            const double RearHeatAssist = H.RearHeatAssistGain * (Input.Horizon ? Input.Horizon->ThermalRearExitRisk : 0.0);
            const double CornerStressThreshold = FMath::Clamp(TriggerThreshold + H.StressRollSpan * Roll - RearHeatAssist, TriggerThreshold, H.StressThreshCap);

            if (State.PressureLevel >= CornerStressThreshold)
            {
                const double MagRoll = TacticalDetail::DeterministicUnitHash(
                    Input.Ego.CarIndex, Input.LapCount, C0->CornerId, 99u);

                bool bAnyCloseLateralNeighbor = false;
                if (Input.SpatialField)
                {
                    for (int32 NIdx = 0; NIdx < Input.SpatialField->NumNeighbors; ++NIdx)
                    {
                        if (FMath::Abs(Input.SpatialField->Neighbors[NIdx].InitialDsM) < Cfg.PressureApexLateralNeighborM)
                        {
                            bAnyCloseLateralNeighbor = true;
                            break;
                        }
                    }
                }
                const int32 OutwardSign = (C0->TurnSign != 0) ? -C0->TurnSign : ((Input.PlannedLineLatM >= 0.0) ? -1 : +1);
                const double DesiredWideM = OutwardSign * FMath::Lerp(Cfg.PressureSafeApexWideMinM, Cfg.PressureSafeApexWideMaxM, MagRoll);
                const double SafeBoundM = FMath::Max(1.0, Input.SafeHalfWidthM - Cfg.PressureSafeApexWhiteLinePadM);
                const double CandidateLat = FMath::Clamp(Input.PlannedLineLatM + DesiredWideM, -SafeBoundM, SafeBoundM);
                const bool bSpeedSafeForApexWide = (C0->MinApexSpeedMps <= Cfg.PressureApexWideMaxApexSpeedMps);
                double SafeWideOffset = (bAnyCloseLateralNeighbor || !bSpeedSafeForApexWide)
                    ? 0.0 : (CandidateLat - Input.PlannedLineLatM);
                if (bHasClosePursuer && ((SafeWideOffset * (RearThreatLatM - Input.Ego.LateralM)) > 0.0)
                    && FMath::Abs(RearThreatLatM - Input.Ego.LateralM) < Cfg.PressureApexLatThreatPadM)
                {
                    SafeWideOffset = 0.0;
                }

                if (bDeadAsternBehind)
                {
                    if (FMath::Abs(SafeWideOffset) >= H.MinValidWideOffM)
                    {
                        State.ActiveMistakeCornerId = C0->CornerId;
                        State.MistakeCooldownS = Cfg.PressureMistakeCooldownS;
                        ++State.MistakesTriggered;
                        State.ActiveMistakeFlavor = 1;
                        State.MistakeTimerS = FMath::Lerp(H.MistakeDurLoS - 0.05, H.MistakeDurHiS - 0.10, MagRoll);
                        State.BrakeDelayBiasM = 0.0;
                        State.ApexWideOffsetM = SafeWideOffset;
                        State.ExitThrottleScale = 1.0;
                        State.PressureLevel *= H.MistakePostPressureKeep;
                    }
                }
                else
                {
                    const bool bPreferExitHesitation = bInCornerExitWindow
                        || (RearFlashC > H.MistakeExitHesitationRearFlashC) || (MagRoll > H.MistakeExitHesitationRollThresh) || (FMath::Abs(SafeWideOffset) < H.MinValidWideOffM);

                    State.ActiveMistakeCornerId = C0->CornerId;
                    State.MistakeCooldownS = Cfg.PressureMistakeCooldownS;
                    ++State.MistakesTriggered;

                    if (bPreferExitHesitation)
                    {
                        State.ActiveMistakeFlavor = 2;
                        State.MistakeTimerS = FMath::Lerp(H.MistakeDurLoS, H.MistakeDurHiS, MagRoll);
                        State.BrakeDelayBiasM = 0.0;
                        State.ApexWideOffsetM = 0.0;
                        State.ExitThrottleScale = FMath::Lerp(Cfg.PressureSafeExitThrottleMax, Cfg.PressureSafeExitThrottleMin, MagRoll);
                    }
                    else
                    {
                        State.ActiveMistakeFlavor = 1;
                        State.MistakeTimerS = FMath::Lerp(H.MistakeDurLoS, H.MistakeDurHiS - 0.05, MagRoll);
                        State.BrakeDelayBiasM = 0.0;
                        State.ApexWideOffsetM = SafeWideOffset;
                        State.ExitThrottleScale = FMath::Lerp(Cfg.PressureSafeExitThrottleMax, Cfg.PressureSafeExitThrottleMin, MagRoll);
                    }
                    State.PressureLevel *= H.MistakePostPressureKeep;
                }
            }
        }
    }

    Out.PressureLevel = State.PressureLevel;
    Out.bMistakeActive = (State.MistakeTimerS > 0.0);
    if (Out.bMistakeActive)
    {
        Out.BrakeDelayBiasM = State.BrakeDelayBiasM;
        Out.ApexWideOffsetM = State.ApexWideOffsetM;
        Out.ExitThrottleScale = State.ExitThrottleScale;
    }
    return Out;
}
}
