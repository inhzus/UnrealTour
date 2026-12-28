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
        // [Physical] m/s^2: standard gravitational acceleration.
        inline constexpr double GravityMps2 = 9.81;
        // [Physical] m: rear & forward span of continuous high-speed aero commitment preview window
        // covering corner entry, apex, AND exit (replaces entry-only DistToEntryM <= 155 m).
        inline constexpr double SweeperPreviewBackM = -25.0;
        inline constexpr double SweeperPreviewAheadM = 145.0;
        // [Physical] m: local forward window checking for an immediate heavy braking zone (e.g. Stowe)
        // without looking past a fast sweeper (e.g. Maggotts) into the following slow complex (Becketts).
        inline constexpr double SweeperLocalBrakeCheckM = 60.0;
        inline constexpr double SweeperPreviewStepM = 10.0;
        // [Physical] m/s: minimum ego speed (162 km/h) and forward reference speed (151 km/h) for aero commitment.
        inline constexpr double SweeperMinEgoSpeedMps = 45.0;
        inline constexpr double SweeperMinRefSpeedMps = 42.0;
        // [Physical] m/s^2: minimum forward planned accel distinguishing flat-out/lift sweepers from heavy braking zones (e.g. Stowe -18 m/s^2).
        inline constexpr double SweeperMinRefAccelMps2 = -5.5;
        // [Physical] g: peak lateral acceleration V_ref^2 * |K| / g threshold defining high-speed aero commitment.
        inline constexpr double SweeperPeakAeroLatG = 1.20;
        // [Physical] m: symmetric finite-difference half-span reconstructing road centerline curvature K_road = K_line - d^2(n_plan)/ds^2
        // so straightened racing lines over high-speed bends (e.g. RaidillonExit) never mask off-line road lateral-G load.
        inline constexpr double RoadCurvFiniteDiffStepM = 20.0;

        // [Physical] m: rear span past a vertical crest deferring aggressive pull-outs until +35 m onto the straight.
        inline constexpr double CrestPreviewBackM = -35.0;
        inline constexpr double CrestPreviewAheadM = 145.0;
        // [Physical] m/s: ego speed threshold (180 km/h) for high-speed vertical-crest tire unloading guard.
        inline constexpr double CrestMinEgoSpeedMps = 50.0;
        // [Physical] g: vertical crest unloading threshold a_z_unload = V^2 * (-VertCurv) / g > 0.20 g (Raidillon crest).
        inline constexpr double CrestUnloadThresholdG = 0.20;
        // [Physical] m^-1: explicit steep convex crest curvature floor (fallback for synthetic steep crest profiles).
        inline constexpr double CrestUnloadVertCurvFloorInvM = -0.008;

        // [Physical] m: gentle C6 CleanAirWakeEscape lateral offset envelope [0.55 .. 0.90 m].
        inline constexpr double CleanAirMinOffsetM = 0.55;
        inline constexpr double CleanAirMaxOffsetM = 0.90;
        inline constexpr double CleanAirCoolMaxOffsetM = 0.84;
        inline constexpr double CleanAirDraftOffsetGainM = 0.35;
        // [Physical] dimensionless: maximum effective curvature ratio K_eff / K_opt allowed for C6
        // so C6 never tightens inside the apex radius of Eau Rouge / Copse.
        inline constexpr double CleanAirMaxCurvRatio = 1.03;
        // [Physical] m^-1: minimum curvature below which a segment is straight for C6 curvature-ratio checks.
        inline constexpr double CleanAirStraightCurvInvM = 0.0022;
        // [Physical] m: forward preview span checking K_eff <= 1.03 * K_opt for C6.
        inline constexpr double CleanAirCurvCheckSpanM = 80.0;
        inline constexpr double CleanAirCurvCheckStepM = 20.0;

        // [Physical] Real slingshot tow-stay & pull-out timing before braking boards (Item 351 AI 4.2 Wave 2):
        // D_pullout = clamp(V * 0.95 + 22.0, 52.0, 105.0) m (~1.1 s before braking zone) so trailing cars
        // hold wake core on long straights down to 5.2 m before slingshotting cleanly out for braking!
        inline constexpr double PullOutTimeBeforeBrakeS = 0.95;  // s: lateral transition lead time before braking board
        inline constexpr double PullOutBaseBufferM      = 22.0;  // m: base spatial margin before turn-in
        inline constexpr double PullOutDistMinM         = 52.0;  // m: minimum pull-out distance before braking
        inline constexpr double PullOutDistMaxM         = 105.0; // m: maximum pull-out distance before braking
        inline constexpr double PullOutWindowMarginM    = 35.0;  // m: DistToBrakeM <= D_pullout + 35 m pull-out window onset
        inline constexpr double TowStayMinGapM          = 5.2;   // m: hold tow core down to 5.2 m on long straights
        inline constexpr double TowStayMaxGapM          = 42.0;  // m: upper wake-holding range on long straights
        inline constexpr double TowStayFastCloseGapM    = 5.5;   // m: close-range slingshot gap trigger
        inline constexpr double TowStayFastCloseMps     = 1.2;   // m/s: closing speed releasing tow-stay at <= 5.5 m
        inline constexpr double TowStayMaxClosingMps    = 2.05;  // m/s: strong closing speed (+7.4 kph) releasing tow-stay early before inline follower drags

        // [Physical] Authentic non-inverted 3-lap stint thermal management (Item 352 AI 4.2 Wave 3):
        // L1 sprinters (TireManagement < 0.45: CHG/APX) push slightly harder on L1 (+0.35% corner pace),
        // building thermal surface load faster -> mild physical -0.4%..-0.8% late-stint fade on L2/L3;
        // Tire-masters (TireManagement >= 0.85: WSP/PRC) conserve slip gently on L1 -> hold optimal
        // 85-102 C full grip window on L2/L3 for genuine late-stint counter-attacks!
        inline constexpr double SprinterTireMgmtCeiling     = 0.45;   // dimensionless: TireManagement ceiling for L1 sprinters
        inline constexpr double SprinterTireMgmtFull        = 0.25;   // dimensionless: full L1 sprinter weight
        inline constexpr double TireMasterMinMgmt           = 0.85;   // dimensionless: TireManagement floor for tire-masters
        inline constexpr double TireMasterFullMgmt          = 0.96;   // dimensionless: full tire-master weight
        inline constexpr double SprinterL1CornerPaceBoost   = 0.0035; // dimensionless: +0.35% L1 corner push
        inline constexpr double TireMasterL1ConserveTrim    = 0.0025; // dimensionless: -0.25% gentle L1 slip management
        inline constexpr double SprinterLateFadeTreadOnC    = 80.0;   // deg C: warmed bulk tread onset for late-stint thermal load
        inline constexpr double SprinterLateFadeTreadFullC  = 88.0;   // deg C: full warmed bulk tread for L2/L3 stint fade
        inline constexpr double SprinterLateFadeL2Trim      = 0.0045; // dimensionless: -0.45% L2 accumulated thermal fade
        inline constexpr double SprinterLateFadeL3Trim      = 0.0075; // dimensionless: -0.75% L3 accumulated thermal fade
        inline constexpr double ThermalFadeSensSprinter     = 1.15;   // dimensionless: higher overheat fade sensitivity at TireMgmt=0
        inline constexpr double ThermalFadeSensMaster       = 0.55;   // dimensionless: smoother thermal stability at TireMgmt=1
        inline constexpr double ThermalPaceScaleMax         = 1.0040; // dimensionless: upper clamp for L1 sprinter corner push
        inline constexpr double ThermalPaceScaleMin         = 0.9400; // dimensionless: lower clamp under severe overheat

        // [Physical] Unlocked high-pressure micro-mistake calibration (Item 352 AI 4.2 Wave 3):
        // Breaks the 10-11 m bCloseInlineBehind deadlock by forbidding brake-delay / abrupt lift only
        // when a rival is < 4.5 m dead-astern (zero rear-ends!), while allowing controlled slight
        // apex-wide runs (0.35-0.55 m, strictly clamped >= 1.4 m inside white line) and gentle exit
        // throttle hesitation (0.82-0.88) under sustained pressure. Clean air remains strictly 0!
        inline constexpr double PressureTriggerThresholdHigh    = 0.40; // dimensionless (High difficulty)
        inline constexpr double PressureTriggerThresholdNonHigh = 0.36; // dimensionless (Low/Medium difficulty)
        inline constexpr double PressureMinSustainedHighS       = 1.40; // s: sustained pressure duration on High
        inline constexpr double PressureMinSustainedNonHighS    = 1.20; // s: sustained pressure duration on Low/Medium
        inline constexpr double PressureMistakeCooldownS        = 18.0; // s: cooldown between pressure micro-mistakes
        inline constexpr double PressureDeadAsternGapM          = 4.50; // m: dead-astern gap forbidding brake-delay / abrupt lift
        inline constexpr double PressureDeadAsternLatPadM       = 0.35; // m: lateral overlap margin defining dead-astern car
        inline constexpr double PressureSafeApexWideMinM        = 0.35; // m: controlled slight apex-wide lower bound
        inline constexpr double PressureSafeApexWideMaxM        = 0.55; // m: controlled slight apex-wide upper bound
        inline constexpr double PressureSafeApexWhiteLinePadM   = 1.40; // m: strict inward white-line safety margin
        inline constexpr double PressureSafeExitThrottleMin     = 0.82; // dimensionless: gentle exit throttle hesitation floor
        inline constexpr double PressureSafeExitThrottleMax     = 0.88; // dimensionless: gentle exit throttle hesitation ceiling
        inline constexpr double PressureApexLateralNeighborM    = 8.50; // m: longitudinal exclusion forbidding drift into alongside rival
        inline constexpr double PressureApexLatThreatPadM       = 3.20; // m: lateral exclusion forbidding drift toward pursuer
        inline constexpr double PressureApexWideMaxApexSpeedMps = 38.0; // m/s (~137 kph): max corner apex speed permitting outward apex-wide drift
    }

    inline ERacePhase ClassifyRacePhase(
        int32 LapCount,
        int32 LapGoal,
        double TotalProgressM,
        const FAITireThermalSnapshot& Thermal,
        const FDriverDNA& DNA)
    {
        const double FlashOnsetC = DNA.ThermalFlashOnsetC();
        const double TreadOnsetC = DNA.ThermalTreadOnsetC();
        if (Thermal.bValid && (Thermal.FrontMaxFlashC > FlashOnsetC + 4.0
            || Thermal.RearMaxFlashC > FlashOnsetC + 6.0
            || Thermal.FrontMeanTreadC > TreadOnsetC + 3.0))
        {
            return ERacePhase::ThermalRecovery;
        }
        if (LapCount == 0 && TotalProgressM < 900.0)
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

        const double OverheatFlashFrac = FMath::Clamp((PeakFlashC - FlashOnsetC) / 22.0, 0.0, 1.0);
        const double OverheatTreadFrac = FMath::Clamp((PeakTreadC - TreadOnsetC) / 14.0, 0.0, 1.0);
        const double ColdTireFrac = FMath::Clamp((73.0 - MinTreadC) / 18.0, 0.0, 1.0);
        const double GripDeficit = FMath::Clamp(1.0 - MinGripScale, 0.0, 0.20);
        const double WearFrac = FMath::Clamp(MaxWear, 0.0, 1.0);

        // Non-inverted fade sensitivity: low TireManagement sprinters degrade MORE under high heat
        // than skilled TireMasters who manage slip angles cleanly!
        const double UrgencyRelax = (Plan.RacePhase == ERacePhase::ClosingLapUrgency) ? 0.75 : 1.0;
        const double FadeSensitivity = FMath::Lerp(ThermalFadeSensSprinter, ThermalFadeSensMaster, TireMgmt) * UrgencyRelax;

        // Authentic L1-vs-L2/L3 stint thermal crossover (strictly 0.0 for Balanced TireMgmt = 0.75).
        const double SprinterW = (TireMgmt < SprinterTireMgmtCeiling)
            ? FMath::Clamp((SprinterTireMgmtCeiling - TireMgmt) / (SprinterTireMgmtCeiling - SprinterTireMgmtFull), 0.25, 1.0)
            : 0.0;
        const double TireMasterW = (TireMgmt >= TireMasterMinMgmt)
            ? FMath::Clamp((TireMgmt - TireMasterMinMgmt) / FMath::Max(0.01, TireMasterFullMgmt - TireMasterMinMgmt), 0.35, 1.0)
            : 0.0;
        const double WarmLoadW = SmoothStepRange(SprinterLateFadeTreadOnC, SprinterLateFadeTreadFullC, PeakTreadC);
        double StintThermalPaceDelta = 0.0;
        double StintThermalGripTrim = 0.0;
        if (Input.LapCount == 0)
        {
            // L1: Sprinters push slightly harder (+0.35%) while tires are fresh; tire-masters conserve gently (-0.25%).
            if (SprinterW > 0.0 && OverheatFlashFrac <= 0.05 && ColdTireFrac <= 0.25)
            {
                StintThermalPaceDelta = +SprinterL1CornerPaceBoost * SprinterW;
            }
            else if (TireMasterW > 0.0)
            {
                StintThermalPaceDelta = -TireMasterL1ConserveTrim * TireMasterW;
                StintThermalGripTrim = 0.0020 * TireMasterW;
            }
        }
        else if (SprinterW > 0.0 && WarmLoadW > 0.0)
        {
            // L2/L3: Sprinters who pushed L1 carry accumulated thermal surface load (-0.45% L2, -0.75% L3).
            const double LateFadeBase = (Input.LapCount >= 2) ? SprinterLateFadeL3Trim : SprinterLateFadeL2Trim;
            StintThermalPaceDelta = -LateFadeBase * SprinterW * WarmLoadW;
            StintThermalGripTrim = LateFadeBase * SprinterW * WarmLoadW;
        }

        Plan.ThermalGripConservatism = FMath::Clamp(
            1.0 - (0.028 * OverheatFlashFrac * FadeSensitivity
                + 0.018 * OverheatTreadFrac * FadeSensitivity
                + 0.022 * ColdTireFrac
                + 0.035 * WearFrac
                + 0.32 * GripDeficit
                + StintThermalGripTrim),
            0.91, 1.0);
        Plan.ThermalPaceScale = FMath::Clamp(
            1.0 + StintThermalPaceDelta
                - (0.022 * OverheatFlashFrac * FadeSensitivity
                + 0.014 * OverheatTreadFrac * FadeSensitivity
                + 0.015 * ColdTireFrac
                + 0.028 * WearFrac
                + 0.24 * GripDeficit),
            ThermalPaceScaleMin, ThermalPaceScaleMax);
        // Elevated rear flash skin temperature feeds directly into pressure-gated exit slip risk.
        Plan.ThermalRearExitRisk = FMath::Clamp((Input.Thermal.RearMaxFlashC - 108.0) / 22.0, 0.0, 1.0);
    }

    // 1. Race-phase strategic modulation (RFC Section 1.4).
    switch (Plan.RacePhase)
    {
    case ERacePhase::Lap1Survival:
        Plan.MinPassUtilityThreshold = 0.55;
        Plan.SideBySideExtraClearanceM = 0.25;
        Plan.DefenseAssertivenessScale = 0.85;
        break;
    case ERacePhase::ClosingLapUrgency:
        Plan.MinPassUtilityThreshold = 0.28;
        Plan.SideBySideExtraClearanceM = 0.0;
        Plan.DefenseAssertivenessScale = 1.20;
        break;
    case ERacePhase::ThermalRecovery:
        Plan.MinPassUtilityThreshold = 0.44;
        Plan.SideBySideExtraClearanceM = 0.10;
        Plan.DefenseAssertivenessScale = 0.90;
        break;
    case ERacePhase::MidRaceSetup:
    default:
        Plan.MinPassUtilityThreshold = 0.36;
        Plan.SideBySideExtraClearanceM = 0.0;
        Plan.DefenseAssertivenessScale = 1.0;
        break;
    }

    // 2. Query 2-3 consecutive corners ahead across a speed-scaled 350-650 m horizon.
    const double HorizonM = FMath::Clamp(350.0 + (Input.Ego.SpeedMps - 30.0) * 6.0, 350.0, 650.0);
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
        Plan.bOppositeSignLinkedHandover = (C0->GapToNextCornerM < 120.0 && C0->NextCornerSign == -C0->TurnSign)
            || (C1 && C1->TurnSign == -C0->TurnSign && C0->GapToNextCornerM < 120.0);

        Plan.bTightHairpinAhead = (C0->bIsHairpinOrChicane && C0->DistToEntryM <= 145.0)
            || (Input.MidCurvAbs > 0.0155);
    }

    // Continuous full-span high-speed aero commitment & vertical-crest unloading guard (Wave 1 Item 326):
    // Evaluates track preview over [-25 m, +145 m] (aero lat-G) and [-35 m, +145 m] (crest unloading)
    // around Ego.StationM so Raidillon crest / Eau Rouge / Maggotts stay protected across entry, apex,
    // AND exit until +35 m past the crest onto Kemmel Straight.
    bool bVerticalCrestUnload = false;
    bool bInHighSpeedAeroCommitment = false;
    if (Input.TrackPreview && Input.TrackPreview->HasSamples())
    {
        using namespace TacticalDetail::TacticalCal;
        double MinRefVForward = 999.0;
        double MinRefAccForward = 99.0;
        double PeakAeroLatG = 0.0;
        double PeakCrestUnloadG = 0.0;
        double MinVertCurvInvM = 0.0;

        for (double DistM = CrestPreviewBackM; DistM <= CrestPreviewAheadM + 0.5; DistM += SweeperPreviewStepM)
        {
            const double SampleS = Input.Ego.StationM + DistM;
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = 7.2, RAcc = 0.0, RVertK = 0.0;
            FTourAISpatialField::SampleTrackPreview(
                *Input.TrackPreview, SampleS, RV, RK, RLat, RHw, RAcc, &RVertK);

            if (DistM >= 0.0 && DistM <= SweeperLocalBrakeCheckM + 0.5)
            {
                MinRefVForward = FMath::Min(MinRefVForward, RV);
                MinRefAccForward = FMath::Min(MinRefAccForward, RAcc);
            }
            if (DistM >= SweeperPreviewBackM && DistM <= SweeperPreviewAheadM)
            {
                // Reconstruct physical road-centerline curvature K_road = K_line - d^2(n_plan)/ds^2
                // so a straightened optimal racing line cannot mask the true off-line road lateral G!
                double DummyV = 0.0, DummyK = 0.0, LatMinus = 0.0, LatPlus = 0.0, DummyHw = 7.2, DummyAcc = 0.0;
                FTourAISpatialField::SampleTrackPreview(
                    *Input.TrackPreview, SampleS - RoadCurvFiniteDiffStepM, DummyV, DummyK, LatMinus, DummyHw, DummyAcc);
                FTourAISpatialField::SampleTrackPreview(
                    *Input.TrackPreview, SampleS + RoadCurvFiniteDiffStepM, DummyV, DummyK, LatPlus, DummyHw, DummyAcc);
                const double PlanSecondDerivInvM = (LatPlus - 2.0 * RLat + LatMinus)
                    / (RoadCurvFiniteDiffStepM * RoadCurvFiniteDiffStepM);
                const double RoadCurvInvM = RK - PlanSecondDerivInvM;
                const double EffAbsK = FMath::Max(FMath::Abs(RK), FMath::Abs(RoadCurvInvM));
                const double AeroLatG = (RV * RV * EffAbsK) / GravityMps2;
                PeakAeroLatG = FMath::Max(PeakAeroLatG, AeroLatG);
            }
            if (RVertK < 0.0)
            {
                MinVertCurvInvM = FMath::Min(MinVertCurvInvM, RVertK);
                const double UnloadSpeedMps = FMath::Max(RV, Input.Ego.SpeedMps);
                const double UnloadG = (UnloadSpeedMps * UnloadSpeedMps * (-RVertK)) / GravityMps2;
                PeakCrestUnloadG = FMath::Max(PeakCrestUnloadG, UnloadG);
            }
        }

        const bool bAeroSweeperSpan = (Input.Ego.SpeedMps > SweeperMinEgoSpeedMps)
            && (PeakAeroLatG > SweeperPeakAeroLatG)
            && (MinRefVForward > SweeperMinRefSpeedMps)
            && (MinRefAccForward > SweeperMinRefAccelMps2);
        bVerticalCrestUnload = (Input.Ego.SpeedMps > CrestMinEgoSpeedMps)
            && (MinRefVForward > SweeperMinRefSpeedMps)
            && (MinRefAccForward > SweeperMinRefAccelMps2)
            && ((PeakCrestUnloadG > CrestUnloadThresholdG) || (MinVertCurvInvM < CrestUnloadVertCurvFloorInvM));
        bInHighSpeedAeroCommitment = bAeroSweeperSpan || bVerticalCrestUnload;
    }

    bool bRapidHighGEsses = false;
    bool bTopoFallbackSweeper = false;
    if (C0)
    {
        const bool bC0AeroSweep = C0->bIsHighSpeedAeroSweeper && C0->DistToEntryM <= 155.0;
        const bool bC1AeroSweep = C1 && C1->bIsHighSpeedAeroSweeper && C1->DistToEntryM <= 135.0
            && C0->MinApexSpeedMps > 46.0;
        bRapidHighGEsses = C0->bIsLinkedComplex
            && (C0->OvertakeScore < 0.28)
            && (C0->PeakAeroLatG >= 1.32)
            && (C0->MinApexSpeedMps >= 33.0)
            && (C0->DistToEntryM <= 120.0)
            && (Input.Ego.SpeedMps > 33.0);
        bTopoFallbackSweeper = (bC0AeroSweep || bC1AeroSweep) && (Input.Ego.SpeedMps > 42.0);
    }
    Plan.bHighSpeedSweeperAhead = bInHighSpeedAeroCommitment || bRapidHighGEsses || bTopoFallbackSweeper;

    // 3. Pull-out timing D_pullout(V) right before braking boards (Item 351 AI 4.2 Wave 2):
    //    clamp(V * 0.95 + 22.0, 52.0, 105.0) m (~1.1 s before braking zone) so attackers maximize
    //    straight-line slipstream tow before executing a crisp lane change and establishing overlap!
    {
        using namespace TacticalDetail::TacticalCal;
        Plan.PullOutDistBeforeBrakeM = FMath::Clamp(
            Input.Ego.SpeedMps * PullOutTimeBeforeBrakeS + PullOutBaseBufferM,
            PullOutDistMinM, PullOutDistMaxM);
    }

    // 4. Read lead car's defensive posture, inside corridor openness, pull-out timing, and exit leverage.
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
            const bool bLeadMovingInside = (Ahead->LateralVelMps * InsideSign) > 0.45;
            const double MinInsideRoomNeededM = CombinedHalfW + 0.85;
            const double LeadInsideOffsetFromPlanM = (LeadLatM - Input.PlannedLineLatM) * InsideSign;

            // Lead is genuinely defending inside ONLY when positioned off the optimal line toward the inside
            // (or parked tightly on the inside edge leaving < 1 car width before turn-in), not merely on the
            // normal racing line near apex.
            const bool bBeforeTurnIn = (C0->DistToEntryM > 8.0) || (C0->DistToApexM > 24.0);
            Plan.bLeadDefendingInside = bBeforeTurnIn
                && ((LeadInsideOffsetFromPlanM >= 0.90 && DistToInsideEdgeM < MinInsideRoomNeededM + 1.35)
                    || (LeadInsideOffsetFromPlanM >= 1.60)
                    || (DistToInsideEdgeM < CombinedHalfW + 0.55 && (LeadLatM * InsideSign) > 1.00)
                    || (DistToInsideEdgeM < 3.4 && LeadInsideOffsetFromPlanM >= 0.45 && bLeadMovingInside));
            Plan.bLeadInsideOpen = (DistToInsideEdgeM >= MinInsideRoomNeededM) && !bLeadMovingInside;
        }

        // Stay tucked in slipstream on long straights down to 5.2 m well before the pull-out window
        // (DistToBrakeM > PullOutDistBeforeBrakeM + 35 m) so attackers arrive with full slingshot tow!
        // Evaluate potential longitudinal wake at dn=0 so cars exiting a bend slightly off-line tuck
        // back INTO the wake core instead of staying stranded 3 m off-line with 0 live draft!
        const double Draft = Input.SpatialField->Wake.DraftFactor;
        const double PotentialTowDraft = FTourAISpatialField::ComputeWakeFactor(
            Ahead->InitialBumperGapM, 0.0, Input.Ego.SpeedMps, Ahead->HalfWidthM);
        {
            using namespace TacticalDetail::TacticalCal;
            const double ClosingMps = Input.Ego.SpeedMps - Ahead->SpeedMps;
            const bool bCloseSlingshotRelease = (Ahead->InitialBumperGapM <= TowStayFastCloseGapM)
                && (ClosingMps >= TowStayFastCloseMps);
            const bool bOnStraightBeforeBrake = (C0->DistToBrakeM > Plan.PullOutDistBeforeBrakeM + PullOutWindowMarginM)
                && (Input.NearCurvAbs < 0.0028);
            if (bOnStraightBeforeBrake && PotentialTowDraft >= 0.12
                && Ahead->InitialBumperGapM > TowStayMinGapM && Ahead->InitialBumperGapM < TowStayMaxGapM
                && !bCloseSlingshotRelease
                && ClosingMps < TowStayMaxClosingMps)
            {
                Plan.bStayInTowBeforePullOut = true;
            }
            Plan.bInPullOutWindow = (C0->DistToBrakeM <= Plan.PullOutDistBeforeBrakeM + PullOutWindowMarginM && C0->DistToBrakeM > -30.0)
                || (Ahead->InitialBumperGapM <= TowStayMinGapM)
                || bCloseSlingshotRelease
                || (ClosingMps >= TowStayMaxClosingMps && Ahead->InitialBumperGapM <= 22.0);
        }

        // Multi-corner exit-leverage evaluation: when squaring off c0 (La Source, Aintree, Luffield, Chapel)
        // onto a long straight beats a low-percentage dive into a covered or tight entry!
        const bool bNextCornerGoodPass = (C1 && C1->OvertakeScore >= 0.55);
        const bool bLowOrCoveredEntry = Plan.bLeadDefendingInside
            || (C0->OvertakeScore < 0.44)
            || (Plan.RacePhase == ERacePhase::Lap1Survival && C0->bIsHairpinOrChicane);
        if (C0->ExitLeverageScore >= 0.42 && bLowOrCoveredEntry
            && C0->DistToEntryM <= 155.0 && C0->DistToExitM > 15.0)
        {
            Plan.bPreferExitSetupOverDive = true;
        }
        else if (C0->ExitLeverageScore >= 0.65 && bNextCornerGoodPass && Plan.bLeadDefendingInside
            && C0->DistToEntryM <= 170.0)
        {
            Plan.bPreferExitSetupOverDive = true;
        }

        // 5. Safe C6 Clean-Air Wake Escape Line (Wave 1 Item 326):
        //    Gentle 0.55-0.90 m lateral offset strictly when K_eff <= 1.03 * K_opt (never tightening
        //    inside apex radius of Eau Rouge / Copse!) and never over an unloaded vertical crest!
        const double TireMgmt = FMath::Clamp(Input.DriverDNA.TireManagement, 0.0, 1.0);
        const bool bFrontHeating = Input.Thermal.bValid
            && (Input.Thermal.FrontMaxFlashC > Input.DriverDNA.ThermalFlashOnsetC() - 5.0
                || Input.Thermal.FrontMeanTreadC > Input.DriverDNA.ThermalTreadOnsetC() - 2.0);
        const double MinDraftForEscape = (bFrontHeating || TireMgmt >= 0.75) ? 0.11 : 0.16;
        const bool bInDirtyAirWindow = (Plan.RacePhase != ERacePhase::Lap1Survival)
            && !bVerticalCrestUnload
            && (Ahead->InitialBumperGapM >= 7.5 && Ahead->InitialBumperGapM <= (bFrontHeating ? 39.0 : 35.0))
            && (Draft >= MinDraftForEscape)
            && (Input.Ego.SpeedMps >= (bFrontHeating ? 43.0 : 46.0))
            && (Input.MidCurvAbs < 0.0088)
            && (C0->MinApexSpeedMps >= (bFrontHeating ? 42.0 : 45.0))
            && (Plan.bHighSpeedSweeperAhead || (C0->PeakAeroLatG >= (bFrontHeating ? 1.18 : 1.25) && C0->DistToEntryM <= 105.0));
        if (bInDirtyAirWindow)
        {
            using namespace TacticalDetail::TacticalCal;
            const double ThermalBoostM = (Plan.RacePhase == ERacePhase::ThermalRecovery)
                ? 0.14 : (bFrontHeating ? (0.06 + 0.08 * TireMgmt) : (0.04 * TireMgmt));
            const double UpperBoundMagM = (bFrontHeating || Plan.RacePhase == ERacePhase::ThermalRecovery)
                ? CleanAirMaxOffsetM : CleanAirCoolMaxOffsetM;
            const double DesiredMagM = FMath::Clamp(
                CleanAirMinOffsetM + CleanAirDraftOffsetGainM * Draft + ThermalBoostM,
                CleanAirMinOffsetM, UpperBoundMagM);
            const double EscapeBoundM = FMath::Min(Input.SafeHalfWidthM - 0.65, 3.25);

            // Evaluate exact displaced curvature ratio K_eff / K_opt across [0, 80 m] so C6 NEVER
            // tightens inside an aero sweeper apex beyond 1.03 * K_opt!
            auto EvaluateCleanAirSign = [&](int32 Sign, double& OutActualOffsetM, double& OutMaxCurvRatio) -> bool
            {
                const double CandLatM = FMath::Clamp(
                    Input.PlannedLineLatM + double(Sign) * DesiredMagM, -EscapeBoundM, EscapeBoundM);
                OutActualOffsetM = CandLatM - Input.PlannedLineLatM;
                if (FMath::Abs(OutActualOffsetM) < CleanAirMinOffsetM)
                {
                    OutMaxCurvRatio = 99.0;
                    return false;
                }
                double WorstRatio = 1.0;
                if (Input.TrackPreview && Input.TrackPreview->HasSamples())
                {
                    for (double DistM = 0.0; DistM <= CleanAirCurvCheckSpanM + 0.5; DistM += CleanAirCurvCheckStepM)
                    {
                        double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = 7.2, RAcc = 0.0;
                        FTourAISpatialField::SampleTrackPreview(
                            *Input.TrackPreview, Input.Ego.StationM + DistM, RV, RK, RLat, RHw, RAcc);
                        const double AbsK = FMath::Abs(RK);
                        if (AbsK > CleanAirStraightCurvInvM)
                        {
                            const bool bInside = (RK * OutActualOffsetM) > 0.0;
                            const double Ratio = bInside
                                ? (1.0 / FMath::Max(0.20, 1.0 - AbsK * FMath::Abs(OutActualOffsetM)))
                                : (1.0 / (1.0 + AbsK * FMath::Abs(OutActualOffsetM)));
                            WorstRatio = FMath::Max(WorstRatio, Ratio);
                        }
                    }
                }
                else if (C0 && C0->TurnSign != 0 && FMath::Abs(Input.UpcomingSignedCurvInvM) > CleanAirStraightCurvInvM)
                {
                    const bool bInside = (C0->TurnSign * Sign) > 0;
                    const double AbsK = FMath::Abs(Input.UpcomingSignedCurvInvM);
                    WorstRatio = bInside
                        ? (1.0 / FMath::Max(0.20, 1.0 - AbsK * FMath::Abs(OutActualOffsetM)))
                        : (1.0 / (1.0 + AbsK * FMath::Abs(OutActualOffsetM)));
                }
                OutMaxCurvRatio = WorstRatio;
                return WorstRatio <= CleanAirMaxCurvRatio;
            };

            // Prefer outside of the immediate bend (widening radius, K_eff < K_opt) rather than tightening
            // the inside apex; fall back to opposite side only if it also satisfies K_eff <= 1.03 * K_opt.
            const double LeadLatM = Input.Ego.LateralM + Ahead->InitialDnM;
            int32 PreferredSign = (Plan.InsideSign != 0)
                ? -Plan.InsideSign
                : ((LeadLatM >= Input.PlannedLineLatM) ? -1 : +1);
            double PrefOffM = 0.0, PrefRatio = 99.0;
            double AltOffM = 0.0, AltRatio = 99.0;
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

            if (FMath::Abs(ChosenOffM) >= CleanAirMinOffsetM)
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
    FPressureMistakeOutput Out;
    const double SafeDt = FMath::Max(1.e-4, Input.Dt);
    State.MistakeCooldownS = FMath::Max(0.0, State.MistakeCooldownS - SafeDt);

    // 1. Detect genuine racing pressure (HARD GATE: strictly FALSE in clean air!).
    //    Pressure sources:
    //      (a) Pursuing rival behind within < 0.60 s (and < 32 m bumper gap),
    //      (b) Active wheel-to-wheel side-by-side or active defense under threat,
    //      (c) Heavy braking into dirty air (AeroDraft > 0.25) with elevated tire flash temp (> 110 C).
    double CloseRearGapS = 99.0;
    double RearThreatLatM = Input.Ego.LateralM;
    bool bHasClosePursuer = false;
    bool bCloseCarInlineAhead = false;
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        const double RefSpeedMps = FMath::Max(18.0, Input.Ego.SpeedMps);
        if (Field.ClosestBehindIdx != INDEX_NONE)
        {
            const FNeighborPrediction& Behind = Field.Neighbors[Field.ClosestBehindIdx];
            if (Behind.InitialBumperGapM >= 0.0 && Behind.InitialBumperGapM <= 34.0)
            {
                CloseRearGapS = Behind.InitialBumperGapM / RefSpeedMps;
                if (CloseRearGapS < 0.60)
                {
                    bHasClosePursuer = true;
                    RearThreatLatM = Input.Ego.LateralM + Behind.InitialDnM;
                }
            }
        }
        // Check rear-quarter blind-spot threats as well.
        for (int32 RearIdx : { Field.ClosestRearLeftIdx, Field.ClosestRearRightIdx })
        {
            if (RearIdx == INDEX_NONE) continue;
            const FNeighborPrediction& Rq = Field.Neighbors[RearIdx];
            if (Rq.InitialBumperGapM >= 0.0 && Rq.InitialBumperGapM <= 18.0)
            {
                const double GapS = Rq.InitialBumperGapM / RefSpeedMps;
                if (GapS < 0.60)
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
            if (Ahead.InitialBumperGapM < 18.0)
            {
                bCloseCarInlineAhead = true;
            }
        }
    }

    const double LiveDraft = Input.SpatialField ? Input.SpatialField->Wake.DraftFactor : 0.0;
    const double PeakFlashC = Input.Thermal.bValid
        ? FMath::Max(Input.Thermal.FrontMaxFlashC, Input.Thermal.RearMaxFlashC) : 85.0;
    const double RearFlashC = Input.Thermal.bValid ? Input.Thermal.RearMaxFlashC : 85.0;
    const bool bDirtyAirThermalBraking = (LiveDraft >= 0.25) && (Input.Ego.AccelMps2 < -3.0) && (PeakFlashC > 110.0);

    const bool bUnderGenuinePressure = bHasClosePursuer || Input.bSideBySide || Input.bActiveDefense || bDirtyAirThermalBraking;
    Out.bUnderGenuinePressure = bUnderGenuinePressure;

    // 2. Integrate cognitive stress with DNA.PressureComposure & Step 13 thermal amplification.
    if (bUnderGenuinePressure)
    {
        State.SustainedPressureS += SafeDt;
        const double Vulnerability = Input.DriverDNA.PressureVulnerability();
        const double GapIntensity = bHasClosePursuer
            ? FMath::Clamp((0.62 - CloseRearGapS) / 0.48, 0.35, 1.35)
            : (Input.bActiveDefense ? 0.95 : (Input.bSideBySide ? 0.85 : 0.65));
        const double ThermalAmp = (PeakFlashC > 106.0)
            ? FMath::Clamp(1.0 + 0.035 * (PeakFlashC - 106.0), 1.0, 1.75) : 1.0;
        const double TargetStress = FMath::Clamp(0.68 * Vulnerability * GapIntensity * ThermalAmp, 0.0, 1.0);
        const double RiseRate = 0.36 * Vulnerability * ThermalAmp;
        State.PressureLevel = FMath::FInterpTo(State.PressureLevel, FMath::Max(State.PressureLevel, TargetStress), SafeDt, RiseRate);
    }
    else
    {
        // Clean air: decay pressure rapidly and clear sustained pressure timer.
        State.SustainedPressureS = FMath::Max(0.0, State.SustainedPressureS - SafeDt * 2.5);
        State.PressureLevel = FMath::FInterpTo(State.PressureLevel, 0.0, SafeDt, 0.35);
    }
    State.PeakPressureLevel = FMath::Max(State.PeakPressureLevel, State.PressureLevel);

    // 3. Dead-astern rear-end safety guard (Item 352 AI 4.2 Wave 3):
    //    Breaks the legacy 10-11 m bCloseInlineBehind deadlock! Only forbids sudden brake-delay /
    //    abrupt throttle lift when a rival is < 4.5 m directly dead-astern (zero rear-ends!), while
    //    allowing controlled slight apex-wide runs (0.35-0.55 m, >= 1.4 m inside white line) and
    //    gentle exit throttle hesitation (0.82-0.88) under sustained pressure!
    using namespace TacticalDetail::TacticalCal;
    bool bDeadAsternBehind = false;
    if (Input.SpatialField)
    {
        const FSpatialField& Field = *Input.SpatialField;
        for (int32 RearIdx : { Field.ClosestBehindIdx, Field.ClosestRearLeftIdx, Field.ClosestRearRightIdx })
        {
            if (RearIdx == INDEX_NONE) continue;
            const FNeighborPrediction& Behind = Field.Neighbors[RearIdx];
            if (Behind.InitialBumperGapM < PressureDeadAsternGapM
                && FMath::Abs(Behind.InitialDnM) < (Input.Ego.HalfWidthM + Behind.HalfWidthM + PressureDeadAsternLatPadM))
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
            // Never allow brake-delay or throttle lift when a rival is < 4.5 m dead-astern!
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

    // 4. Trigger a bounded, recoverable micro-mistake ONLY when under genuine sustained pressure
    //    past the standing-start T1 launch funnel (never during ERacePhase::Lap1Survival < 900 m!).
    //    HARD INVARIANT: bUnderGenuinePressure MUST be true -> ZERO clean-air mistakes on High or any tier!
    const FHorizonCornerRef* C0 = (Input.Horizon && Input.Horizon->NumCorners > 0 && Input.Horizon->Corners[0].bValid)
        ? &Input.Horizon->Corners[0] : nullptr;
    const bool bInStandingStartFunnel = (Input.Horizon != nullptr)
        && (Input.Horizon->RacePhase == ERacePhase::Lap1Survival);
    const double TriggerThreshold = Input.bHighDifficulty ? PressureTriggerThresholdHigh : PressureTriggerThresholdNonHigh;
    const double MinSustainedS = Input.bHighDifficulty ? PressureMinSustainedHighS : PressureMinSustainedNonHighS;

    if (bUnderGenuinePressure
        && !bInStandingStartFunnel
        && !Input.bSideBySide
        && !bCloseCarInlineAhead
        && State.MistakeTimerS <= 0.0
        && State.MistakeCooldownS <= 0.0
        && State.PressureLevel >= TriggerThreshold
        && State.SustainedPressureS >= MinSustainedS
        && Input.Ego.SpeedMps > 20.0
        && C0 != nullptr
        && !C0->bIsHighSpeedAeroSweeper)
    {
        const bool bInBrakeEntryWindow = ((C0->DistToBrakeM <= 85.0) || (C0->DistToApexM > 12.0 && C0->DistToApexM <= 165.0))
            && (C0->MinApexSpeedMps < 48.0);
        const bool bInCornerExitWindow = (C0->DistToApexM <= 24.0 || C0->DistToExitM <= 55.0)
            && (C0->MinApexSpeedMps < 48.0);
        if ((bInBrakeEntryWindow || bInCornerExitWindow) && C0->CornerId != State.ActiveMistakeCornerId)
        {
            // Deterministic per-corner stress breaking-point threshold modulated by rear tire heat (zero FMath::Rand!).
            const double Roll = TacticalDetail::DeterministicUnitHash(
                Input.Ego.CarIndex, Input.LapCount, C0->CornerId, uint32(Input.DriverDNA.Archetype) + 7u);
            const double RearHeatAssist = 0.08 * (Input.Horizon ? Input.Horizon->ThermalRearExitRisk : 0.0);
            const double CornerStressThreshold = FMath::Clamp(TriggerThreshold + 0.14 * Roll - RearHeatAssist, TriggerThreshold, 0.68);

            if (State.PressureLevel >= CornerStressThreshold)
            {
                const double MagRoll = TacticalDetail::DeterministicUnitHash(
                    Input.Ego.CarIndex, Input.LapCount, C0->CornerId, 99u);

                // Compute safe outward apex-wide offset strictly clamped >= 1.4 m inside white line
                // and strictly away from any nearby neighbor (zero lateral contact risk!).
                bool bAnyCloseLateralNeighbor = false;
                if (Input.SpatialField)
                {
                    for (int32 NIdx = 0; NIdx < Input.SpatialField->NumNeighbors; ++NIdx)
                    {
                        if (FMath::Abs(Input.SpatialField->Neighbors[NIdx].InitialDsM) < PressureApexLateralNeighborM)
                        {
                            bAnyCloseLateralNeighbor = true;
                            break;
                        }
                    }
                }
                const int32 OutwardSign = (C0->TurnSign != 0) ? -C0->TurnSign : ((Input.PlannedLineLatM >= 0.0) ? -1 : +1);
                const double DesiredWideM = OutwardSign * FMath::Lerp(PressureSafeApexWideMinM, PressureSafeApexWideMaxM, MagRoll);
                const double SafeBoundM = FMath::Max(1.0, Input.SafeHalfWidthM - PressureSafeApexWhiteLinePadM);
                const double CandidateLat = FMath::Clamp(Input.PlannedLineLatM + DesiredWideM, -SafeBoundM, SafeBoundM);
                const bool bSpeedSafeForApexWide = (C0->MinApexSpeedMps <= PressureApexWideMaxApexSpeedMps);
                double SafeWideOffset = (bAnyCloseLateralNeighbor || !bSpeedSafeForApexWide)
                    ? 0.0 : (CandidateLat - Input.PlannedLineLatM);
                if (bHasClosePursuer && ((SafeWideOffset * (RearThreatLatM - Input.Ego.LateralM)) > 0.0)
                    && FMath::Abs(RearThreatLatM - Input.Ego.LateralM) < PressureApexLatThreatPadM)
                {
                    SafeWideOffset = 0.0;
                }

                // If < 4.5 m dead-astern behind, forbid brake-delay & throttle lift completely;
                // only emit pure controlled outward apex-wide drift if laterally clear!
                if (bDeadAsternBehind)
                {
                    if (FMath::Abs(SafeWideOffset) >= 0.20)
                    {
                        State.ActiveMistakeCornerId = C0->CornerId;
                        State.MistakeCooldownS = PressureMistakeCooldownS;
                        ++State.MistakesTriggered;
                        State.ActiveMistakeFlavor = 1;
                        State.MistakeTimerS = FMath::Lerp(0.80, 1.05, MagRoll);
                        State.BrakeDelayBiasM = 0.0;
                        State.ApexWideOffsetM = SafeWideOffset;
                        State.ExitThrottleScale = 1.0;
                        State.PressureLevel *= 0.45;
                    }
                }
                else
                {
                    const bool bPreferExitHesitation = bInCornerExitWindow
                        || (RearFlashC > 106.0) || (MagRoll > 0.45) || (FMath::Abs(SafeWideOffset) < 0.20);

                    State.ActiveMistakeCornerId = C0->CornerId;
                    State.MistakeCooldownS = PressureMistakeCooldownS;
                    ++State.MistakesTriggered;

                    if (bPreferExitHesitation)
                    {
                        // Flavor 2: Gentle corner-exit throttle hesitation (0.82-0.88, no brake slam!),
                        // costing ~0.20-0.30 s exit traction with zero rear-end risk (gap >= 4.5 m).
                        State.ActiveMistakeFlavor = 2;
                        State.MistakeTimerS = FMath::Lerp(0.85, 1.15, MagRoll);
                        State.BrakeDelayBiasM = 0.0;
                        State.ApexWideOffsetM = 0.0;
                        State.ExitThrottleScale = FMath::Lerp(PressureSafeExitThrottleMax, PressureSafeExitThrottleMin, MagRoll);
                    }
                    else
                    {
                        // Flavor 1: Controlled slight apex-wide run (0.35-0.55 m, strictly >= 1.4 m inside white line)
                        // paired with gentle exit throttle hesitation (0.82-0.88) opening clean switchback windows!
                        State.ActiveMistakeFlavor = 1;
                        State.MistakeTimerS = FMath::Lerp(0.85, 1.10, MagRoll);
                        State.BrakeDelayBiasM = 0.0; // No sudden brake-delay spike in traffic
                        State.ApexWideOffsetM = SafeWideOffset;
                        State.ExitThrottleScale = FMath::Lerp(PressureSafeExitThrottleMax, PressureSafeExitThrottleMin, MagRoll);
                    }
                    // Release half of accumulated pressure after the human bobble.
                    State.PressureLevel *= 0.45;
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
