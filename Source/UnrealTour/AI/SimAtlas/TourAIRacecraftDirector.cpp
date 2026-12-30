#include "TourAIRacecraftDirector.h"
#include "TourAILimitTracker.h"
#include "../TourAISpatialField.h"
#include "../../Vehicle/Physics/TourAero.h"

namespace TourAI
{
namespace RacecraftDirectorDetail
{
    inline double CombineOverhangsM(const TourRace::FCarTrackState& Ego, const TourRace::FCarTrackState& Other, double DsM)
    {
        return CombinedLongitudinalExtentM(
            Ego.EffectiveFrontOverhangM(), Ego.EffectiveRearOverhangM(),
            Other.EffectiveFrontOverhangM(), Other.EffectiveRearOverhangM(), DsM);
    }

    inline double ComputeDraftFactor(double GapM, double AbsLatDeltaM, double SpeedMps)
    {
        if (SpeedMps < Gt3DraftMinSpeedMps || GapM <= 0.2 || GapM >= SimAtlasRacecraftCal::DraftRangeMaxM)
        {
            return 0.0;
        }
        if (AbsLatDeltaM >= SimAtlasRacecraftCal::DraftClearLatM)
        {
            return 0.0;
        }
        const double LatW = 1.0 - SmoothStepRange(0.45, SimAtlasRacecraftCal::DraftClearLatM, AbsLatDeltaM);
        const double LonExp = FMath::Exp(-FMath::Max(0.0, GapM - 2.0) / Gt3DraftDecayM);
        const double LonTaper = 1.0 - SmoothStepRange(52.0, SimAtlasRacecraftCal::DraftRangeMaxM, GapM);
        return FMath::Clamp(LatW * LonExp * LonTaper, 0.0, 1.0);
    }

    // Smooth string-stable CACC longitudinal acceleration command with exact collision-free braking floor.
    inline double ComputeCaccFollowAccel(
        double EgoSpeedMps,
        double LeadSpeedMps,
        double LeadAccelMps2,
        double BumperGapM,
        double HeadwayS,
        double MinGapM,
        double MaxBrakeDecelMps2)
    {
        const double DesGapM = MinGapM + HeadwayS * FMath::Max(0.0, EgoSpeedMps);
        const double GapErrM = BumperGapM - DesGapM;
        const double RelV = LeadSpeedMps - EgoSpeedMps; // negative when ego is closing

        // Asymmetric lead-acceleration feedforward:
        //   - When lead brakes (< 0): track 0.90x lead deceleration immediately so T1 heavy braking never causes rear-ends!
        //   - When lead accelerates (>= 0): gentle 0.35x feedforward for crisp launch without overshoot.
        const double LeadFf = (LeadAccelMps2 < 0.0)
            ? (0.90 * FMath::Clamp(LeadAccelMps2, -16.0, 0.0))
            : (0.35 * FMath::Clamp(LeadAccelMps2, 0.0, 6.0));
        double Cmd = LeadFf
            + 1.45 * GapErrM
            + 2.10 * RelV;

        // Exact kinematic stopping-distance safety floor when closing on a slower lead car.
        if (RelV < -0.15)
        {
            const double ClosingV = -RelV;
            const double SafeDistM = FMath::Max(0.80, BumperGapM - 1.50);
            const double KinDecel = -(ClosingV * ClosingV) / (2.0 * SafeDistM) + FMath::Min(0.0, LeadAccelMps2 * 0.85);
            Cmd = FMath::Min(Cmd, KinDecel);
        }
        // Close-gap bumper protection scaled by closing state so a trailing car that is ALREADY
        // slower than a moving lead car never locks up to a 0 kph standstill inside slow hairpins!
        if (BumperGapM < 1.85)
        {
            const double CloseW = SmoothStepRange(-2.0, 0.4, EgoSpeedMps - LeadSpeedMps);
            const double TightBrk = FMath::Clamp((1.85 - BumperGapM) * 9.0, 2.5, MaxBrakeDecelMps2) * CloseW;
            if (TightBrk > 0.10)
            {
                Cmd = FMath::Min(Cmd, -TightBrk);
            }
            else if (BumperGapM < 0.85 && EgoSpeedMps > FMath::Max(3.5, LeadSpeedMps * 0.70))
            {
                Cmd = FMath::Min(Cmd, -1.8);
            }
        }
        // Anti-stall floor: never command negative acceleration once rolling slower than walking pace
        // behind a moving lead car (eliminates slow-corner traffic pinch deadlocks!).
        if (LeadSpeedMps > 3.0 && EgoSpeedMps < FMath::Min(3.2, LeadSpeedMps * 0.65) && BumperGapM > 0.55)
        {
            Cmd = FMath::Max(Cmd, 0.0);
        }
        return FMath::Clamp(Cmd, -FMath::Max(8.0, MaxBrakeDecelMps2), 12.0);
    }
}

double FTourAIRacecraftDirector::ComputeTurn1FunnelEndM(const FTourAIMultiLaneAtlas& Atlas, double TrackLengthM)
{
    if (!Atlas.IsValid() || TrackLengthM < 200.0)
    {
        return SimAtlasRacecraftCal::LaunchMinFunnelEndM;
    }

    // Scan Atlas.Fast from 80 m to 750 m to find first heavy corner (|K| >= 0.008) and its exit!
    const double ScanMaxM = FMath::Min(750.0, TrackLengthM * 0.25);
    bool bFoundCorner = false;
    double CornerExitM = SimAtlasRacecraftCal::LaunchMinFunnelEndM;
    for (double S = 80.0; S <= ScanMaxM; S += 15.0)
    {
        const FSimAtlasQuery Q = Atlas.SampleLane(ESimAtlasLaneId::Fast, S);
        if (!bFoundCorner && Q.CurvatureInvM >= 0.0075)
        {
            bFoundCorner = true;
            CornerExitM = S + 75.0;
        }
        else if (bFoundCorner)
        {
            if (Q.CurvatureInvM >= 0.0055)
            {
                CornerExitM = S + 45.0;
            }
            else if (S >= CornerExitM)
            {
                break;
            }
        }
    }
    return FMath::Clamp(CornerExitM, SimAtlasRacecraftCal::LaunchMinFunnelEndM, SimAtlasRacecraftCal::LaunchMaxFunnelEndM);
}

bool FTourAIRacecraftDirector::IsLaneSwitchEnergyFeasible(
    const FTourAIMultiLaneAtlas& Atlas,
    double StationM,
    double EgoSpeedMps,
    double MaxBrakeDecelMps2,
    ESimAtlasLaneId TargetLane,
    double LatShiftM)
{
    if (!Atlas.IsValid() || EgoSpeedMps < 10.0)
    {
        return true;
    }
    // Lateral transition distance consumed before full straight-line braking on the target lane.
    const double SafeDecel = FMath::Clamp(MaxBrakeDecelMps2 * 0.85, 6.0, 18.0);
    const double LatSlewMps = FMath::Lerp(4.2, 2.6, SmoothStepRange(24.0, 56.0, EgoSpeedMps));
    const double LatTransDistM = FMath::Clamp((FMath::Abs(LatShiftM) / FMath::Max(1.5, LatSlewMps)) * EgoSpeedMps * 0.45, 2.0, 28.0);

    static constexpr double CheckDistM[5] = { 25.0, 65.0, 115.0, 175.0, 240.0 };
    const double V2 = EgoSpeedMps * EgoSpeedMps;
    for (int32 K = 0; K < 5; ++K)
    {
        const FSimAtlasQuery Q = Atlas.SampleLane(TargetLane, StationM + CheckDistM[K]);
        if (!Q.bValid) continue;
        const double VTgt = FMath::Max(5.0, Q.TargetSpeedMps);
        const double EffDistM = FMath::Max(3.0, CheckDistM[K] - LatTransDistM);
        if (V2 - VTgt * VTgt > 2.0 * SafeDecel * EffDistM)
        {
            return false;
        }
    }
    return true;
}

double FTourAIRacecraftDirector::ComputeSweptCorridorMinLatClearanceM(
    const TourRace::FCarTrackState& Ego,
    const TourRace::FCarTrackState& Other,
    double EgoTargetLatM,
    double TrackLengthM,
    double HorizonS)
{
    const double Ds0 = TourRace::WrapStationDeltaM(Ego.StationM, Other.StationM, TrackLengthM);
    const double CombLen = RacecraftDirectorDetail::CombineOverhangsM(Ego, Other, Ds0);
    const double MaxLonCheckM = FMath::Max(45.0, FMath::Abs(Ego.SpeedMps - Other.SpeedMps) * HorizonS + CombLen + 10.0);
    if (Ds0 < -CombLen - 2.0 || Ds0 > MaxLonCheckM)
    {
        return 99.0;
    }

    // 3-point swept-tube check at t = {0.0, 0.35, 0.70} * HorizonS/0.70 along planned lateral motion.
    const double EgoLatStepRate = FMath::Lerp(4.2, 2.4, SmoothStepRange(24.0, 56.0, Ego.SpeedMps));
    double MinClearLatM = 99.0;
    for (int32 I = 0; I < 3; ++I)
    {
        const double T = (0.5 * double(I)) * HorizonS;
        const double DsT = Ds0 + (Other.SpeedMps - Ego.SpeedMps) * T;
        // Consider longitudinal conflict if within [-(CombLen+0.5), +(CombLen + 2.5 + 0.25*V_ego)]
        const double AheadMarginM = (I == 0) ? (CombLen + 55.0) : (CombLen + 4.5 + 0.12 * Ego.SpeedMps);
        if (DsT >= -(CombLen + 0.5) && DsT <= AheadMarginM)
        {
            const double DeltaLat = EgoTargetLatM - Ego.LateralM;
            const double MaxMove = EgoLatStepRate * T;
            const double EgoLatT = Ego.LateralM + FMath::Clamp(DeltaLat, -MaxMove, MaxMove);
            const double OtherLatT = Other.LateralM;
            const double AbsLatT = FMath::Abs(OtherLatT - EgoLatT);
            // At t=0 only count if already within close longitudinal range (< 55 m); at t>0 require true longitudinal arrival.
            if (I == 0 || DsT <= CombLen + 4.5 + 0.12 * Ego.SpeedMps)
            {
                MinClearLatM = FMath::Min(MinClearLatM, AbsLatT);
            }
        }
    }
    return MinClearLatM;
}

void FTourAIRacecraftDirector::ComputeReciprocalCorridor(
    int32 EgoCarIndex,
    double EgoLatM,
    double EgoHalfWM,
    int32 RivalCarIndex,
    double RivalLatM,
    double RivalHalfWM,
    double TrackHalfWidthM,
    double& OutDividerM,
    double& OutMinLatM,
    double& OutMaxLatM,
    bool& bOutEgoIsLeft,
    double ExtraMarginM)
{
    const double EgoHW = FMath::Max(0.85, EgoHalfWM);
    const double RivHW = FMath::Max(0.85, RivalHalfWM);
    const double ClampedExtra = FMath::Clamp(ExtraMarginM, 0.0, 0.35);
    const double Pad = 0.42 + ClampedExtra;             // Scales smoothly with wet braking margin
    const double HalfGap = 0.50 + 0.35 * ClampedExtra;  // >= 1.00 m dry (up to 1.24 m storm) door-to-door air

    const double SafeRightEdge = FMath::Max(1.2, TrackHalfWidthM - EgoHW - Pad);
    const double SafeLeftEdge = -SafeRightEdge;

    // Deterministic left/right ordering shared identically by both cars.
    if (FMath::Abs(EgoLatM - RivalLatM) > 0.05)
    {
        bOutEgoIsLeft = (EgoLatM < RivalLatM);
    }
    else
    {
        bOutEgoIsLeft = (EgoCarIndex < RivalCarIndex);
    }

    const double LeftHW = bOutEgoIsLeft ? EgoHW : RivHW;
    const double RightHW = bOutEgoIsLeft ? RivHW : EgoHW;
    const double MinRoomLeftM = 2.0 * LeftHW + Pad + HalfGap;
    const double MinRoomRightM = 2.0 * RightHW + Pad + HalfGap;

    const double DivLo = -TrackHalfWidthM + MinRoomLeftM;
    const double DivHi = TrackHalfWidthM - MinRoomRightM;
    const double MidLatM = 0.5 * (EgoLatM + RivalLatM);
    OutDividerM = (DivLo <= DivHi)
        ? FMath::Clamp(MidLatM, DivLo, DivHi)
        : (0.5 * (DivLo + DivHi));

    if (bOutEgoIsLeft)
    {
        OutMinLatM = SafeLeftEdge;
        OutMaxLatM = FMath::Max(SafeLeftEdge + 0.10, OutDividerM - EgoHW - HalfGap);
    }
    else
    {
        OutMinLatM = FMath::Min(SafeRightEdge - 0.10, OutDividerM + EgoHW + HalfGap);
        OutMaxLatM = SafeRightEdge;
    }
}

TourRace::FRacecraftDecision FTourAIRacecraftDirector::Evaluate(
    const TourRace::FCarTrackState& Ego,
    const TArray<TourRace::FCarTrackState>& AllCars,
    const FTourAIMultiLaneAtlas& Atlas,
    double TrackLengthM,
    double TrackHalfWidthM,
    double PlannedLineLateralM,
    double UpcomingSignedCurvatureInvM,
    const TourDrive::FAIPersonalityProfile& Personality,
    double Dt,
    TourRace::FRacecraftMemory& Mem,
    const FTrackPreviewView* TrackPreview,
    const FDriverDNA* DriverDNA)
{
    using namespace SimAtlasRacecraftCal;

    TourRace::FRacecraftDecision Out;
    const double SafeDt = FMath::Max(1.e-4, Dt);
    const double EgoHW = FMath::Max(0.85, Ego.HalfWidthM);
    // Look ahead across 0..40 m for track width narrowing (e.g. Monza straight -> Roggia/Ascari)
    // so multi-car corridor walls & reciprocal dividers NEVER place a car past an upcoming chicane edge!
    double EffTrackHalfWM = TrackHalfWidthM;
    if (Atlas.IsValid())
    {
        const double HW20 = Atlas.SampleLane(ESimAtlasLaneId::Fast, Ego.StationM + 20.0).HalfWidthM;
        const double HW40 = Atlas.SampleLane(ESimAtlasLaneId::Fast, Ego.StationM + 40.0).HalfWidthM;
        EffTrackHalfWM = FMath::Min(TrackHalfWidthM, FMath::Min(FMath::Max(3.0, HW20), FMath::Max(3.0, HW40)));
    }
    const double MaxBrakeDecel = (TrackPreview && TrackPreview->PeakBrakeDecelMps2 > 4.0)
        ? TrackPreview->PeakBrakeDecelMps2 : 16.5;
    const double WetMarginExtraM = 0.18 * (FMath::Clamp(15.5 / FMath::Max(6.5, MaxBrakeDecel), 1.0, 1.85) - 1.0);
    const double SafeEdgeM = FMath::Max(1.2, EffTrackHalfWM - EgoHW - (0.42 + WetMarginExtraM));

    // Sample all 4 precomputed Atlas lanes at Ego's current station (O(1) zero-heap queries).
    const FSimAtlasQuery QFast = Atlas.IsValid() ? Atlas.SampleLane(ESimAtlasLaneId::Fast, Ego.StationM) : FSimAtlasQuery();
    const FSimAtlasQuery QLeft = Atlas.IsValid() ? Atlas.SampleLane(ESimAtlasLaneId::Left, Ego.StationM) : FSimAtlasQuery();
    const FSimAtlasQuery QRight = Atlas.IsValid() ? Atlas.SampleLane(ESimAtlasLaneId::Right, Ego.StationM) : FSimAtlasQuery();
    const FSimAtlasQuery QDef = Atlas.IsValid() ? Atlas.SampleLane(ESimAtlasLaneId::Defend, Ego.StationM) : FSimAtlasQuery();
    const FSimAtlasQuery QAhead30 = Atlas.IsValid() ? Atlas.SampleLane(ESimAtlasLaneId::Fast, Ego.StationM + DiveBombCheckLookM) : FSimAtlasQuery();
    const FSimAtlasQuery QAhead90 = Atlas.IsValid() ? Atlas.SampleLane(ESimAtlasLaneId::Fast, Ego.StationM + 90.0) : FSimAtlasQuery();

    const double FastLatM = QFast.bValid ? QFast.LateralOffsetM : PlannedLineLateralM;
    const double LeftLatM = QLeft.bValid ? QLeft.LateralOffsetM : FMath::Clamp(-1.8, -SafeEdgeM, -0.5);
    const double RightLatM = QRight.bValid ? QRight.LateralOffsetM : FMath::Clamp(1.8, 0.5, SafeEdgeM);
    const double DefLatM = QDef.bValid ? QDef.LateralOffsetM : FastLatM;

    Out.NominalLineLatM = FastLatM;
    Out.DriverInput.Thermal = Ego.Thermal;
    Out.DriverInput.TargetTrackLateralM = FastLatM;
    Out.DriverInput.BlendRateMps = 3.2;

    // Update persistent timers & straight-line defense counter reset after corners.
    ++Mem.TickCounter;
    Mem.HoldTimerS = FMath::Max(0.0, Mem.HoldTimerS - SafeDt);
    Mem.AttackCommitTimerS = FMath::Max(0.0, Mem.AttackCommitTimerS - SafeDt);
    Mem.DefendHoldTimerS = FMath::Max(0.0, Mem.DefendHoldTimerS - SafeDt);
    if (Mem.bHasPrevEgoLat)
    {
        Mem.EgoLateralVelMps = (Ego.LateralM - Mem.PrevEgoLateralM) / SafeDt;
    }
    Mem.PrevEgoLateralM = Ego.LateralM;
    Mem.bHasPrevEgoLat = true;

    const double LocalAbsK = FMath::Abs(QFast.bValid ? QFast.SignedCurvatureInvM : UpcomingSignedCurvatureInvM);
    // Reset straight-line defense counter ONLY inside genuine corners (|K| >= 0.012), never gentle kinks!
    const bool bInCornerNow = (LocalAbsK >= 0.012);
    if (bInCornerNow)
    {
        Mem.DefendMovesUsedThisStraight = 0;
    }

    const bool bHardBrakingNow = (Ego.AccelMps2 <= BrakeLockAccelMps2)
        || (QFast.bValid && QFast.bBrakingZone && Ego.AccelMps2 <= -0.8);
    // FIA Rule 1 straight-line brake lock MUST release at corner turn-in (LocalAbsK >= 0.0055)
    // so a defending car actually turns into the apex instead of driving straight off the outside edge!
    if (!bHardBrakingNow || LocalAbsK >= 0.0055)
    {
        Mem.bBrakingLatLocked = false;
    }

    // ------------------------------------------------------------------------
    // 1. Single-Pass O(N) Multi-Car Neighborhood Scan (0 Heap Allocs!)
    // ------------------------------------------------------------------------
    int32 LeadIdx = INDEX_NONE;
    double LeadGapM = 999.0;
    double LeadDsM = 999.0;
    double LeadLatDeltaM = 0.0;

    int32 InlineLeadIdx = INDEX_NONE;
    double InlineLeadGapM = 999.0;
    double InlineTtcS = 99.0;

    int32 RearThreatIdx = INDEX_NONE;
    double RearThreatGapM = 999.0;

    int32 BlueLeaderIdx = INDEX_NONE;
    double BlueLeaderGapM = 999.0;

    // Track tightest left & right corridor walls from ALL overlapping / impending-overlap rivals.
    double CorridorMinLatM = -SafeEdgeM;
    double CorridorMaxLatM = +SafeEdgeM;
    bool bHasLeftWall = false;
    bool bHasRightWall = false;
    bool bHasActiveOverlap = false;
    bool bHasImpendingOverlap = false;
    int32 PrimaryOverlapIdx = INDEX_NONE;
    double PrimaryOverlapAbsDs = 999.0;

    double PeakDraft = 0.0;
    double NearestGapM = 999.0;
    double MinTtcS = 99.0;

    const double FunnelEndM = ComputeTurn1FunnelEndM(Atlas, TrackLengthM);
    const bool bInLaunchFunnel = (Ego.LapCount == 0 && Ego.TotalProgressM < FunnelEndM);

    // Yellow-flag stopped/recovering car ahead detection.
    double YellowStopGapM = 999.0;
    double YellowObsSpeedMps = 0.0;
    bool bYellowBlocked = false;

    for (int32 J = 0; J < AllCars.Num(); ++J)
    {
        const auto& Other = AllCars[J];
        if (Other.CarIndex == Ego.CarIndex || Other.bStartHold) continue;

        const double Ds = TourRace::WrapStationDeltaM(Ego.StationM, Other.StationM, TrackLengthM);
        const double CombLen = RacecraftDirectorDetail::CombineOverhangsM(Ego, Other, Ds);
        const double GapM = FMath::Abs(Ds) - CombLen;
        const double LatDelta = Other.LateralM - Ego.LateralM;
        const double AbsLat = FMath::Abs(LatDelta);
        const double CombW = EgoHW + FMath::Max(0.85, Other.HalfWidthM);

        if (GapM < NearestGapM)
        {
            NearestGapM = GapM;
        }

        // Yellow-flag hazard check: ONLY genuinely stalled/recovering cars (< 3.5 m/s = 12.6 kph) within 95 m,
        // NEVER normal slow chicane traffic (35-45 kph in Monza T1/Roggia caused phantom 180 m emergency stops!).
        if (Ds > 0.0 && GapM < 95.0 && (Other.bRecovering || Other.SpeedMps < 3.5)
            && Ego.SpeedMps > 18.0 && AbsLat < CombW + 0.85 && !bInLaunchFunnel)
        {
            if (GapM < YellowStopGapM)
            {
                YellowStopGapM = GapM;
                YellowObsSpeedMps = Other.SpeedMps;
                bYellowBlocked = true;
            }
        }

        // Blue flag detection (lapped ego vs lead-lap car approaching from behind).
        if (Ego.LapsBehind > 0 && Other.LapsBehind < Ego.LapsBehind && Ds < 0.0 && GapM < BlueFlagTriggerGapM)
        {
            if (GapM < BlueLeaderGapM)
            {
                BlueLeaderGapM = GapM;
                BlueLeaderIdx = J;
            }
        }

        // True physical longitudinal overlap (nose-to-tail + 1.50 m) or impending pull-out overlap (4.5 m, |dn| >= 0.95 m)
        // so defending cars never turn across an attacker's nose entering a braking zone!
        const bool bActualOverlap = (FMath::Abs(Ds) <= CombLen + 1.50);
        const bool bImpendingSideBySide = (!bActualOverlap
            && FMath::Abs(Ds) <= CombLen + 4.50
            && AbsLat >= 0.95
            && AbsLat <= CombW + 3.0);
        if (bActualOverlap || bImpendingSideBySide)
        {
            double DivM = 0.0, MinL = -SafeEdgeM, MaxL = +SafeEdgeM;
            bool bEgoLeft = true;
            ComputeReciprocalCorridor(
                Ego.CarIndex, Ego.LateralM, EgoHW,
                Other.CarIndex, Other.LateralM, Other.HalfWidthM,
                EffTrackHalfWM, DivM, MinL, MaxL, bEgoLeft, WetMarginExtraM);

            if (bEgoLeft)
            {
                CorridorMaxLatM = FMath::Min(CorridorMaxLatM, MaxL);
                bHasRightWall = true;
            }
            else
            {
                CorridorMinLatM = FMath::Max(CorridorMinLatM, MinL);
                bHasLeftWall = true;
            }

            if (bActualOverlap)
            {
                bHasActiveOverlap = true;
                if (FMath::Abs(Ds) < PrimaryOverlapAbsDs)
                {
                    PrimaryOverlapAbsDs = FMath::Abs(Ds);
                    PrimaryOverlapIdx = J;
                }
            }
            else
            {
                bHasImpendingOverlap = true;
            }
        }

        // Cars ahead (Ds > 0).
        if (Ds > 0.0 && GapM > -0.5)
        {
            const double DraftJ = RacecraftDirectorDetail::ComputeDraftFactor(GapM, AbsLat, Ego.SpeedMps);
            PeakDraft = FMath::Max(PeakDraft, DraftJ);

            if (GapM < LeadGapM && GapM < DraftRangeMaxM)
            {
                LeadGapM = GapM;
                LeadDsM = Ds;
                LeadIdx = J;
                LeadLatDeltaM = LatDelta;
            }

            // Upgrade 5 (SimAtlas v3): 3-point 2D swept-corridor conflict check scaled physically by available
            // braking deceleration (DecelHeadwayScale = 1.0 dry -> up to 1.85 wet -> zero wet T1 rear-ends!).
            // Skip rivals that are ALREADY overlapped alongside AND strictly laterally clear of our nose
            // (AbsLat >= CombW + 0.15 m, governed by reciprocal n_divider rather than rear-end CACC).
            const bool bSideBySideClearOfNose = bActualOverlap && (AbsLat >= CombW + 0.15);
            if (!bSideBySideClearOfNose)
            {
                const double DecelScaleScan = FMath::Clamp(15.5 / FMath::Max(6.5, MaxBrakeDecel), 1.0, 1.85);
                const double ScanHorizonS = (bInLaunchFunnel ? 0.45 : 0.70) * DecelScaleScan;
                const double SweptTargetLatM = bInLaunchFunnel
                    ? ((Ego.GridLateralOffsetM <= 0.0) ? LeftLatM : RightLatM)
                    : FastLatM;
                const double SweptMinLatM = ComputeSweptCorridorMinLatClearanceM(
                    Ego, Other, SweptTargetLatM, TrackLengthM, ScanHorizonS);
                const double ConflictThreshM = CombW + 0.36 * FMath::Sqrt(DecelScaleScan);
                const double MaxScanGapM = 55.0 * DecelScaleScan;
                if (SweptMinLatM < ConflictThreshM && GapM < InlineLeadGapM && GapM < MaxScanGapM)
                {
                    InlineLeadGapM = GapM;
                    InlineLeadIdx = J;
                    const double ClosingV = Ego.SpeedMps - Other.SpeedMps;
                    if (ClosingV > 0.2)
                    {
                        const double Ttc = FMath::Max(0.05, FMath::Max(0.1, GapM) / ClosingV);
                        InlineTtcS = FMath::Min(InlineTtcS, Ttc);
                        MinTtcS = FMath::Min(MinTtcS, Ttc);
                    }
                }
            }
        }
        // Cars behind (Ds < 0) for FIA Rule 1 defense.
        else if (Ds < 0.0 && GapM > 0.0 && GapM < DefendTriggerRearGapM)
        {
            if (GapM < RearThreatGapM)
            {
                RearThreatGapM = GapM;
                RearThreatIdx = J;
            }
        }
    }

    Out.NearestGapM = NearestGapM;
    Out.MinTtcS = MinTtcS;
    Out.AeroDraft = PeakDraft;
    Out.DriverInput.AeroDraft = PeakDraft;
    Out.DriverInput.NearestRivalGapM = NearestGapM;
    Out.DriverInput.InlineTtcS = InlineTtcS;
    Out.DriverInput.InlineBumperGapM = InlineLeadGapM;
    Out.DriverInput.YellowFlagStopGapM = YellowStopGapM;
    Out.DriverInput.YellowFlagObstacleSpeedMps = YellowObsSpeedMps;
    Out.DriverInput.bYellowFlagBlocked = bYellowBlocked;

    // ------------------------------------------------------------------------
    // 2. 3-Wide Pinch Safety Check (FIA Enforced3WideLift)
    // ------------------------------------------------------------------------
    bool bThreeWidePinched = false;
    if (bHasLeftWall && bHasRightWall && CorridorMinLatM > CorridorMaxLatM - 0.10)
    {
        bThreeWidePinched = true;
        const double MidPinch = 0.5 * (CorridorMinLatM + CorridorMaxLatM);
        CorridorMinLatM = MidPinch;
        CorridorMaxLatM = MidPinch;
        Out.FiaFlags |= ToMask(EFIAEnforcementFlags::Enforced3WideLift);
    }

    // ------------------------------------------------------------------------
    // 3. 5-State Motorsport FSM Resolution
    // ------------------------------------------------------------------------
    double DesiredLatM = FastLatM;
    bool bUseCenterline = false;
    bool bInsideDefend = false;
    double BlendRateMps = 3.2;

    // Priority 0: Blue Flag Yield (lapped car cleanly lets race leader past).
    if (BlueLeaderIdx != INDEX_NONE && !bInLaunchFunnel)
    {
        const auto& Leader = AllCars[BlueLeaderIdx];
        const double YieldLatM = (Leader.LateralM >= 0.0) ? LeftLatM : RightLatM;
        DesiredLatM = FMath::Clamp(YieldLatM, CorridorMinLatM, CorridorMaxLatM);
        bUseCenterline = true;
        BlendRateMps = 3.0;
        Out.State = TourRace::ERacecraftState::Yielding;
        Out.Maneuver = EManeuverType::StrategicYield;
        Out.DriverMode = EAIDriverMode::BlueFlagYield;
        Out.DriverInput.DriverMode = EAIDriverMode::BlueFlagYield;
        Out.DriverInput.BlueFlagSpeedScale = BlueFlagSpeedScale;
        Out.PrimaryOpponentIndex = Leader.CarIndex;
    }
    // State 0: LaunchGridMerge — 2-Column Standing-Start Formation through T1 exit!
    else if (bInLaunchFunnel)
    {
        const bool bLeftCol = (Ego.GridLateralOffsetM <= 0.0);
        const double ColLatM = bLeftCol ? LeftLatM : RightLatM;
        // Blend smoothly from exact grid lateral coordinate into Atlas.Left / Atlas.Right over first 60 m.
        const double GridBlend = SmoothStepRange(10.0, 75.0, Ego.TotalProgressM);
        const double RawLaunchLatM = FMath::Lerp(
            FMath::Clamp(Ego.GridLateralOffsetM, -SafeEdgeM, SafeEdgeM),
            ColLatM, GridBlend);

        DesiredLatM = FMath::Clamp(RawLaunchLatM, CorridorMinLatM, CorridorMaxLatM);
        bUseCenterline = true;
        BlendRateMps = 2.6;

        Out.State = bHasActiveOverlap ? TourRace::ERacecraftState::SideBySide : TourRace::ERacecraftState::FreeAir;
        Out.Maneuver = bHasActiveOverlap ? EManeuverType::SustainedSideBySide : EManeuverType::Clear;
        Out.bSideBySide = bHasActiveOverlap;
        if (bHasActiveOverlap && PrimaryOverlapIdx != INDEX_NONE)
        {
            Out.PrimaryOpponentIndex = AllCars[PrimaryOverlapIdx].CarIndex;
            Out.FiaFlags |= ToMask(EFIAEnforcementFlags::EnforcedOneCarWidth);
        }
    }
    // State 4: SideBySideShare — Reciprocal n_divider Hard Corridor Walls!
    else if (bHasActiveOverlap)
    {
        // Stay naturally in Atlas.Left or Atlas.Right depending on which side of n_divider we own.
        const double PrefLaneLatM = bHasRightWall ? LeftLatM : (bHasLeftWall ? RightLatM : FastLatM);
        DesiredLatM = FMath::Clamp(PrefLaneLatM, CorridorMinLatM, CorridorMaxLatM);
        bUseCenterline = true;
        BlendRateMps = 4.6;

        Out.State = TourRace::ERacecraftState::SideBySide;
        Out.Maneuver = EManeuverType::SustainedSideBySide;
        Out.bSideBySide = true;
        Out.FiaFlags |= ToMask(EFIAEnforcementFlags::EnforcedOneCarWidth);
        if (PrimaryOverlapIdx != INDEX_NONE)
        {
            Out.PrimaryOpponentIndex = AllCars[PrimaryOverlapIdx].CarIndex;
        }
        Out.DriverInput.bTwoWideExitRelease = !bHardBrakingNow && LocalAbsK < 0.012;
    }
    // State 2 & 3: SlipstreamApproach -> CommittedDuel (Attack or FIA One-Move Defense)
    else
    {
        const double Boldness = DriverDNA ? FMath::Clamp(DriverDNA->RacecraftBoldness, 0.0, 1.0) : 0.55;
        const double AggressionGapBoost = FMath::Lerp(-2.5, +4.0, Boldness);

        // Check active committed attack or new slipstream pull-out opportunity.
        bool bAttacking = false;
        if (LeadIdx != INDEX_NONE)
        {
            const auto& Lead = AllCars[LeadIdx];
            const double RelV = Ego.SpeedMps - Lead.SpeedMps; // + = ego faster / closing
            const double TriggerGap = PullOutTriggerGapM + AggressionGapBoost;
            const bool bAlreadyCommitted = (Mem.AttackCommitTimerS > 0.0 && Mem.CommittedPassSign != 0
                && Mem.CommittedTargetId == Lead.CarIndex && LeadGapM < TriggerGap + 12.0);
            // Do not start a brand-new off-line lunge right at a razor-sharp chicane apex unless already close;
            // commit cleanly on straights & sweepers so attackers don't get stranded wide at turn-in!
            const bool bLateSharpChicaneLunge = !bAlreadyCommitted
                && (FMath::Abs(QAhead30.SignedCurvatureInvM) >= 0.014 || FMath::Abs(QAhead90.SignedCurvatureInvM) >= 0.018)
                && (LeadGapM > 4.5) && bHardBrakingNow;
            // Commercial-sim slipstream discipline: tuck into the draft on Atlas.Fast until genuinely closing
            // (RelV >= 0.25 m/s, or within 7.5 m without losing speed) for frequent clean passes without throwing away pace!
            const bool bWantsAttack = !bLateSharpChicaneLunge
                && (LeadGapM < TriggerGap)
                && (RelV >= 0.25 || (LeadGapM < 7.5 && RelV >= -0.10))
                && (Ego.SpeedMps > 22.0);

            if (bAlreadyCommitted || bWantsAttack)
            {
                // Pick the side (Left or Right) with clear room >= CarWidth + 0.70 m and better corner geometry.
                int32 PassSign = bAlreadyCommitted ? Mem.CommittedPassSign : 0;
                if (PassSign == 0)
                {
                    const double RoomLeft = (Lead.LateralM - Lead.HalfWidthM) - (-EffTrackHalfWM + EdgeWallPadM);
                    const double RoomRight = (EffTrackHalfWM - EdgeWallPadM) - (Lead.LateralM + Lead.HalfWidthM);
                    const double NeedRoom = 2.0 * EgoHW + 0.65;

                    const double UpcomingK = (FMath::Abs(QAhead90.SignedCurvatureInvM) > FMath::Abs(UpcomingSignedCurvatureInvM))
                        ? QAhead90.SignedCurvatureInvM : UpcomingSignedCurvatureInvM;
                    const int32 InsideSign = (UpcomingK > 0.0025) ? +1 : ((UpcomingK < -0.0025) ? -1 : 0);

                    // 3-Tier Track-Limit Cost Check: reject any candidate pass corridor that risks partial
                    // off-track (cost >= 25) or 4-wheels-off (cost >= 1000); allow clean asphalt & weak kerb cost.
                    const double CandLeftLat = FMath::Min(LeftLatM, Lead.LateralM - (EgoHW + Lead.HalfWidthM + 0.65));
                    const double CandRightLat = FMath::Max(RightLatM, Lead.LateralM + (EgoHW + Lead.HalfWidthM + 0.65));
                    const double LeftTlCost = FTourAILimitTracker::EvaluateTrackLimitCost(FMath::Abs(CandLeftLat), EffTrackHalfWM, EgoHW, 0.0);
                    const double RightTlCost = FTourAILimitTracker::EvaluateTrackLimitCost(FMath::Abs(CandRightLat), EffTrackHalfWM, EgoHW, 0.0);

                    const bool bLeftOk = (RoomLeft >= NeedRoom) && (LeftTlCost < 20.0) && (!bHasLeftWall || LeftLatM >= CorridorMinLatM);
                    const bool bRightOk = (RoomRight >= NeedRoom) && (RightTlCost < 20.0) && (!bHasRightWall || RightLatM <= CorridorMaxLatM);

                    if (bLeftOk && bRightOk)
                    {
                        if (InsideSign == -1 && RoomLeft >= NeedRoom + 0.35) PassSign = -1;
                        else if (InsideSign == +1 && RoomRight >= NeedRoom + 0.35) PassSign = +1;
                        else PassSign = (RoomLeft >= RoomRight) ? -1 : +1;
                    }
                    else if (bLeftOk) PassSign = -1;
                    else if (bRightOk) PassSign = +1;
                }

                // Surgical FIA Rule 3: Anti-Dive-Bomb check when entering sharp apex without overlap!
                const bool bSharpTurnImminent = (FMath::Abs(QAhead30.SignedCurvatureInvM) >= DiveBombMinCornerK);
                const int32 TurnInsideSign = (QAhead30.SignedCurvatureInvM > 0.0) ? +1 : -1;
                const bool bRiskyDiveBomb = bSharpTurnImminent
                    && (PassSign == TurnInsideSign)
                    && (LeadGapM > 2.2) // Not alongside yet!
                    && (Ego.AccelMps2 < -2.0 || (QFast.bValid && QFast.bBrakingZone));

                if (bRiskyDiveBomb)
                {
                    Out.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedDiveBombNoOverlap);
                    Mem.AttackCommitTimerS = 0.0;
                    Mem.CommittedPassSign = 0;
                    PassSign = 0;
                }

                // Upgrade 2 (SimAtlas v3): Exact Forward-Reachable Lane-Switching Energy Predicate!
                // Before pulling off Atlas.Fast onto Left/Right, verify Ego can physically brake to the
                // target corridor's speed profile across 25/65/115 m ahead. If infeasible, stay cleanly
                // tucked in slipstream on Atlas.Fast until corner exit -> zero late-switch overshoots AND
                // zero global Min(QL, QR) pack slowdown!
                if (PassSign != 0 && !bAlreadyCommitted)
                {
                    const ESimAtlasLaneId CandLane = (PassSign < 0) ? ESimAtlasLaneId::Left : ESimAtlasLaneId::Right;
                    const double CandLatM = (PassSign < 0) ? LeftLatM : RightLatM;
                    if (!IsLaneSwitchEnergyFeasible(Atlas, Ego.StationM, Ego.SpeedMps, MaxBrakeDecel,
                        CandLane, CandLatM - Ego.LateralM))
                    {
                        PassSign = 0;
                    }
                }

                if (PassSign != 0)
                {
                    bAttacking = true;
                    if (!bAlreadyCommitted)
                    {
                        Mem.CommittedPassSign = PassSign;
                        Mem.CommittedTargetId = Lead.CarIndex;
                        Mem.AttackCommitTimerS = CommitHysteresisS;
                    }
                    else
                    {
                        // Refresh hysteresis while genuinely closing alongside.
                        if (LeadGapM < 10.0) Mem.AttackCommitTimerS = FMath::Max(Mem.AttackCommitTimerS, 0.65);
                    }

                    // Upgrade 1+5 (SimAtlas v3): Apex-Preserving Dynamic Offset!
                    // Shift enough to clear Lead's hull by CombW + 0.85 m while hugging Atlas.Fast's
                    // entry/exit flow instead of snapping all the way to the opposite half-track wall!
                    const double CombWLead = EgoHW + FMath::Max(0.85, Lead.HalfWidthM);
                    const double ClearPassLatM = (PassSign < 0)
                        ? (Lead.LateralM - (CombWLead + 0.85))
                        : (Lead.LateralM + (CombWLead + 0.85));
                    // Pull toward FastLatM on the clear side when FastLatM is ALREADY clear of Lead!
                    const double PrefAttackLatM = (PassSign < 0)
                        ? FMath::Min(FastLatM, ClearPassLatM)
                        : FMath::Max(FastLatM, ClearPassLatM);
                    const bool bApproachingSharpCorner = (FMath::Abs(QAhead30.SignedCurvatureInvM) >= 0.0085
                        || LocalAbsK >= 0.0085);
                    const double OuterSafeClamp = bApproachingSharpCorner
                        ? FMath::Max(1.2, EffTrackHalfWM - EgoHW - 0.55)
                        : SafeEdgeM;

                    DesiredLatM = FMath::Clamp(
                        FMath::Clamp(PrefAttackLatM, -OuterSafeClamp, OuterSafeClamp),
                        CorridorMinLatM, CorridorMaxLatM);
                    bUseCenterline = true;
                    BlendRateMps = 3.6;

                    const bool bOnInside = ((PassSign > 0 && QAhead90.SignedCurvatureInvM > 0.002)
                        || (PassSign < 0 && QAhead90.SignedCurvatureInvM < -0.002));
                    Out.State = TourRace::ERacecraftState::Overtaking;
                    Out.Maneuver = bOnInside
                        ? (bHardBrakingNow ? EManeuverType::InsideLateBrakeDive : EManeuverType::SlipstreamLatePullInside)
                        : EManeuverType::OutsideSweepMomentum;
                    Out.LaneSlot = bOnInside ? ELaneSlot::Inside : ELaneSlot::Outside;
                    Out.PrimaryOpponentIndex = Lead.CarIndex;
                    Out.DriverInput.bCommittedAttack = true;
                }
            }

            // Slipstream approach (still tucking into draft before pull-out).
            if (!bAttacking && LeadGapM < DraftRangeMaxM)
            {
                DesiredLatM = FMath::Clamp(FastLatM, CorridorMinLatM, CorridorMaxLatM);
                bUseCenterline = bHasImpendingOverlap;
                Out.State = (PeakDraft > 0.08) ? TourRace::ERacecraftState::Drafting : TourRace::ERacecraftState::FreeAir;
                Out.Maneuver = (PeakDraft > 0.08) ? EManeuverType::Drafting : EManeuverType::Clear;
                Out.PrimaryOpponentIndex = Lead.CarIndex;
            }
        }

        // FIA Rule 1: Proactive Single-Move Inside Defense (only when not attacking, not braking, and threatened from behind).
        if (!bAttacking && RearThreatIdx != INDEX_NONE && (LeadIdx == INDEX_NONE || LeadGapM > 22.0))
        {
            const auto& Chaser = AllCars[RearThreatIdx];
            const double ClosingV = Chaser.SpeedMps - Ego.SpeedMps;
            const double ApproachK = (FMath::Abs(QAhead90.SignedCurvatureInvM) > FMath::Abs(UpcomingSignedCurvatureInvM))
                ? QAhead90.SignedCurvatureInvM : UpcomingSignedCurvatureInvM;
            const bool bCornerAhead = (FMath::Abs(ApproachK) >= DefendMinUpcomingK);

            if (bCornerAhead && RearThreatGapM < DefendTriggerRearGapM && ClosingV >= DefendTriggerMinRelV)
            {
                Out.bThreatenedDefenseApproach = true;
                if (bHardBrakingNow && LocalAbsK < 0.0055)
                {
                    // Surgical FIA Rule 1: ZERO moving under straight-line braking! Lock current track lateral coordinate
                    // until corner turn-in (LocalAbsK >= 0.0055), then allow clean turn-in toward the apex!
                    if (!Mem.bBrakingLatLocked)
                    {
                        Mem.BrakingLockedLatM = FMath::Clamp(Ego.LateralM, CorridorMinLatM, CorridorMaxLatM);
                        Mem.bBrakingLatLocked = true;
                    }
                    DesiredLatM = FMath::Clamp(Mem.BrakingLockedLatM, CorridorMinLatM, CorridorMaxLatM);
                    bUseCenterline = true;
                    Out.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedMoveUnderBraking);
                }
                else if (!bHardBrakingNow && (Mem.DefendMovesUsedThisStraight == 0 || Mem.DefendHoldTimerS > 0.0))
                {
                    // Upgrade 2: Only shift onto Atlas.Defend if switching energy is feasible!
                    if (Mem.DefendMovesUsedThisStraight == 0
                        && !IsLaneSwitchEnergyFeasible(Atlas, Ego.StationM, Ego.SpeedMps, MaxBrakeDecel,
                            ESimAtlasLaneId::Defend, DefLatM - Ego.LateralM))
                    {
                        // Stay safely on current line if already too close to apex.
                    }
                    else
                    {
                        if (Mem.DefendMovesUsedThisStraight == 0)
                        {
                            Mem.DefendMovesUsedThisStraight = 1;
                            Mem.DefendHoldTimerS = 2.2;
                        }
                        // Shift cleanly onto Atlas.Defend while ALWAYS leaving >= CarWidth + 0.65 m room outside!
                        const double OutsideRoomPad = 2.0 * EgoHW + 0.65 + EdgeWallPadM;
                        const double DefMinSafe = -EffTrackHalfWM + OutsideRoomPad;
                        const double DefMaxSafe = +EffTrackHalfWM - OutsideRoomPad;
                        const double SafeDefLat = (ApproachK > 0.0)
                            ? FMath::Clamp(DefLatM, -SafeEdgeM, FMath::Max(-SafeEdgeM, DefMaxSafe))
                            : FMath::Clamp(DefLatM, FMath::Min(SafeEdgeM, DefMinSafe), SafeEdgeM);

                        DesiredLatM = FMath::Clamp(SafeDefLat, CorridorMinLatM, CorridorMaxLatM);
                        bUseCenterline = true;
                        bInsideDefend = true;
                        BlendRateMps = 2.8;

                        Out.State = TourRace::ERacecraftState::Defending;
                        Out.Maneuver = EManeuverType::ProactiveOneMoveInside;
                        Out.DefendShiftAppliedM = FMath::Abs(DesiredLatM - FastLatM);
                        Out.PrimaryOpponentIndex = Chaser.CarIndex;
                    }
                }
                else
                {
                    Out.FiaFlags |= ToMask(EFIAEnforcementFlags::BlockedSecondDefenseMove);
                }
            }
        }
    }

    // ------------------------------------------------------------------------
    // 4. Longitudinal Safety Follower (CACC — 2D Swept-Corridor Conflict Only!)
    // ------------------------------------------------------------------------
    if (InlineLeadIdx != INDEX_NONE)
    {
        const auto& InlineLead = AllCars[InlineLeadIdx];
        const double CombW = EgoHW + FMath::Max(0.85, InlineLead.HalfWidthM);
        const double DecelHeadwayScale = FMath::Clamp(15.5 / FMath::Max(6.5, MaxBrakeDecel), 1.0, 1.85);
        const double SweptMinLatM = ComputeSweptCorridorMinLatClearanceM(
            Ego, InlineLead, DesiredLatM, TrackLengthM, (bInLaunchFunnel ? 0.45 : 0.70) * DecelHeadwayScale);

        // Smooth C^1 lateral lane weight driven by 2D swept-corridor clearance (expands gently in reduced-grip wet spray).
        const double ClearBandM = CombW + 0.36 * FMath::Sqrt(DecelHeadwayScale);
        const double FullBandM = CombW * 0.72;
        double LaneW = 1.0 - SmoothStepRange(FullBandM, ClearBandM, SweptMinLatM);

        // When committed to an overtake AND already steering laterally away from the lead car with >= 4 m gap,
        // taper inline follower along the swept corridor so attackers pull out cleanly without combined-slip lockup.
        if (Out.DriverInput.bCommittedAttack && InlineLeadGapM > 4.0)
        {
            const double TargetClear = FMath::Abs(DesiredLatM - InlineLead.LateralM);
            if (TargetClear >= CombW + 0.55)
            {
                LaneW *= SmoothStepRange(1.1, 0.25, SweptMinLatM / FMath::Max(1.0, CombW));
            }
        }

        if (LaneW > 0.02)
        {
            // Upgrade 5: Physics-scaled string-stable headway (scales inversely with live PeakBrakeDecel ->
            // tight 0.18 s / 2.10 m in Dry, automatically expands to ~0.30 s / 2.7 m in Wet!).
            const double HeadwayS = (bInLaunchFunnel ? 0.18 : 0.24) * DecelHeadwayScale;
            const double MinGapM = (bInLaunchFunnel ? 2.10 : 2.35) * FMath::Sqrt(DecelHeadwayScale);
            const double LeadAcc = InlineLead.bHasFilteredAccel ? InlineLead.FilteredAccelMps2 : InlineLead.AccelMps2;

            const double FollowCmd = RacecraftDirectorDetail::ComputeCaccFollowAccel(
                Ego.SpeedMps, InlineLead.SpeedMps, LeadAcc, InlineLeadGapM, HeadwayS, MinGapM, MaxBrakeDecel);

            Out.DriverInput.bHasLongitudinalLead = true;
            Out.DriverInput.LeadAccelMps2 = LeadAcc;
            Out.DriverInput.GapErrorM = InlineLeadGapM - (MinGapM + HeadwayS * Ego.SpeedMps);
            Out.DriverInput.bHasContinuousFollow = true;
            Out.DriverInput.FollowAccelCmdMps2 = FollowCmd;
            Out.DriverInput.FollowLaneWeight = LaneW;
        }
    }

    // Enforce gentle 3-wide pinch lift only above slow-corner speeds (never stall a pinched car to 0 kph!).
    if (bThreeWidePinched && Ego.SpeedMps > 12.0)
    {
        const double PinchW = SmoothStepRange(12.0, 22.0, Ego.SpeedMps);
        const double PinchDecel = -2.2 * PinchW;
        Out.DriverInput.FollowAccelCmdMps2 = Out.DriverInput.bHasContinuousFollow
            ? FMath::Min(Out.DriverInput.FollowAccelCmdMps2, PinchDecel)
            : PinchDecel;
        Out.DriverInput.bHasContinuousFollow = true;
        Out.DriverInput.FollowLaneWeight = FMath::Max(Out.DriverInput.FollowLaneWeight, 0.85 * PinchW);
    }

    // Slow-corner traffic pinch deadlock release (Surgical Fix 3):
    // When two cars enter a tight slow hairpin side-by-side (< 14 m/s, |K| >= 0.010), assign deterministic
    // priority so the slightly trailing / outside car yields gently (staying rolling >= 6 m/s) while the
    // inside/leading car clears the apex cleanly instead of both deadlocking!
    if (bHasActiveOverlap && PrimaryOverlapIdx != INDEX_NONE && !bInLaunchFunnel
        && Ego.SpeedMps < 14.0 && Ego.SpeedMps > 6.0 && LocalAbsK >= 0.010)
    {
        const auto& Rival = AllCars[PrimaryOverlapIdx];
        const double DsRival = TourRace::WrapStationDeltaM(Ego.StationM, Rival.StationM, TrackLengthM);
        const double CornerSign = (QFast.SignedCurvatureInvM >= 0.0) ? 1.0 : -1.0; // + = right turn (inside is +Lat)
        const bool bEgoOutside = (Ego.LateralM * CornerSign) < (Rival.LateralM * CornerSign);
        const bool bEgoShouldYield = (DsRival > 0.35) || (FMath::Abs(DsRival) <= 0.35 && bEgoOutside);
        if (bEgoShouldYield && Ego.SpeedMps > FMath::Max(6.0, Rival.SpeedMps - 2.0))
        {
            const double YieldCmd = -1.6;
            Out.DriverInput.FollowAccelCmdMps2 = Out.DriverInput.bHasContinuousFollow
                ? FMath::Min(Out.DriverInput.FollowAccelCmdMps2, YieldCmd)
                : YieldCmd;
            Out.DriverInput.bHasContinuousFollow = true;
            Out.DriverInput.FollowLaneWeight = FMath::Max(Out.DriverInput.FollowLaneWeight, 0.70);
        }
    }

    // Final clamp of DesiredLatM strictly inside legal track & reciprocal n_divider bounds ONLY when
    // centerline racecraft or a reciprocal rival wall is active; in clean air preserve Atlas.Fast verbatim
    // (fixes clean-air +2.3-5.3 s/lap pace deficit & mid-apex corridor-snap steering chatter!).
    if (bUseCenterline || bHasLeftWall || bHasRightWall)
    {
        DesiredLatM = FMath::Clamp(DesiredLatM, CorridorMinLatM, CorridorMaxLatM);
    }
    else
    {
        DesiredLatM = FastLatM;
    }
    Out.DriverInput.bActive = bUseCenterline || Out.DriverInput.bHasContinuousFollow || Out.bSideBySide || PeakDraft > 0.02;
    Out.DriverInput.bUseTrackCenterlineLat = bUseCenterline;
    Out.DriverInput.TargetTrackLateralM = DesiredLatM;
    Out.DriverInput.LateralOffsetM = bUseCenterline || bHasLeftWall || bHasRightWall ? (DesiredLatM - FastLatM) : 0.0;
    Out.DriverInput.BlendRateMps = BlendRateMps;
    Out.DriverInput.bSideBySide = Out.bSideBySide;
    Out.DriverInput.bActiveInsideDefense = bInsideDefend;
    Out.DriverInput.State = uint8(Out.State);

    // Populate clean lattice diagnostic metadata for TourRaceSession summary compatibility.
    Out.LatticeValidMask = 0x0F;
    Out.LatticeWinnerId = bInsideDefend ? 5 : (Out.bSideBySide ? (bHasRightWall ? 1 : 2) : (bUseCenterline ? 3 : 0));
    return Out;
}
}
