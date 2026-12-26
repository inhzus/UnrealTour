#pragma once

#include "CoreMinimal.h"

// Pure-C++ FIA Option A1 (ACC + F1 Hybrid) Track-Limits Steward & Qualifying Invalidator.
// Zero UObject/World dependencies so every threshold, advantage filter, 3-strike ladder,
// blatant chicane cut, and Qualifying final-300m rule is deterministically unit-testable
// and runs symmetrically on both Player and AI vehicles (RFC Item 227 / Wave 0 Item 230).
namespace TourRaceRules
{
    // --- Named SI Constants (explicit units & provenance) ---
    inline constexpr double RejoinHysteresisS       = 0.35;   // [Tuned/FIA] s, continuous on-track time to close an excursion
    inline constexpr double ExcursionCooldownS      = 1.00;   // [Tuned/FIA] s, cooldown after rejoin before a new excursion can open
    inline constexpr double GravelNoGainFraction    = 0.15;   // [Real/FIA] dimensionless [0..1], peak gravel fraction indicating gravel trap loss
    inline constexpr double SpeedLossRatioThreshold = 0.85;   // [Tuned/FIA] dimensionless, ExitSpeed/EntrySpeed below which speed was clearly lost
    inline constexpr double SpeedLossMaxChordM      = 6.0;    // [Tuned/FIA] m, max chord shortening eligible for speed-loss no-gain filter
    inline constexpr double MinGainThresholdS       = 0.05;   // [Tuned/FIA] s, non-inside off-track time gain threshold for no-gain verdict
    inline constexpr double SevereCutChordM         = 18.0;   // [Real/FIA] m, inside-corner chord shortening triggering immediate severe cut penalty
    inline constexpr double SevereCutTimeGainS      = 1.00;   // [Real/FIA] s, inside-corner est time gain triggering immediate severe cut penalty
    inline constexpr double MinRefSpeedMps          = 10.0;   // [Tuned] m/s, denominator floor for speed ratio and est time gain
    inline constexpr double PreviewRefSpeedFactor   = 0.90;   // [Tuned] dimensionless, fraction of nominal preview pace used as reference speed
    inline constexpr double CurvatureCornerMinInvM  = 0.0025; // [Real] 1/m (R <= 400 m), signed curvature floor for corner-inside detection
    inline constexpr double QualifyingFinalSectorM  = 300.0;  // [Real/FIA] m, final sector before S/F where cut also invalidates next flying lap
    inline constexpr int32  WarningStrikeLimit      = 3;      // [Real/FIA] F1/ACC 3-strike warning ladder (1/3, 2/3, 3/3 Final Warning)
    inline constexpr double FourthStrikePenaltyS    = 3.0;    // [Real/FIA] s, F1-style +3.0 s time penalty on 4th strike
    inline constexpr double FifthPlusStrikePenaltyS = 5.0;    // [Real/FIA] s, F1-style +5.0 s time penalty on 5th+ strike
    inline constexpr double SevereCutPenaltyS       = 5.0;    // [Real/FIA] s, Option A1 immediate pure +5.0 s penalty for blatant chicane cut
    inline constexpr double BannerNoGainDurationS   = 1.8;    // [Design] s, HUD toast duration for OFF TRACK · NO TIME GAINED
    inline constexpr double BannerWarningDurationS  = 2.2;    // [Design] s, HUD alert duration for TRACK LIMIT 1/3..3/3
    inline constexpr double BannerPenaltyDurationS  = 2.5;    // [Design] s, HUD alert duration for +3.0s / +5.0s / CORNER CUT
    inline constexpr double BannerQualiInvalidS     = 2.5;    // [Design] s, HUD alert duration for LAP INVALID / NEXT LAP INVALID

    enum class EStewardRuleSet : uint8
    {
        RaceFiaA1 = 0, // Race & Spectate: advantage filter, 3-strike ladder, +3s/+5s, severe chicane cut
        Qualifying = 1 // Qualifying: strict LAP INVALID + final-300m NEXT LAP INVALID
    };

    enum class EExcursionPhase : uint8
    {
        OnTrack = 0,
        OffTrackExcursion = 1,
        Cooldown = 2
    };

    enum class EStewardVerdict : uint8
    {
        None = 0,
        OffTrackNoGain = 1,         // 0 strikes, +0.0 s (gravel / speed loss / recovery / no time gained)
        Warning1 = 2,               // Strike 1/3, +0.0 s
        Warning2 = 3,               // Strike 2/3, +0.0 s
        Warning3Final = 4,          // Strike 3/3 Final Warning (Black & White Flag), +0.0 s
        Penalty3s = 5,              // Strike 4, +3.0 s
        Penalty5s = 6,              // Strike 5+, +5.0 s
        SevereCutPenalty5s = 7,     // Blatant inside corner/chicane cut, immediate +5.0 s
        QualiLapInvalid = 8,        // Qualifying: current lap invalidated
        QualiLapAndNextInvalid = 9  // Qualifying: cut in final 300 m -> current + next lap invalidated
    };

    struct FStewardEvent
    {
        EStewardVerdict Verdict = EStewardVerdict::None;
        int32 StrikeNumber = 0;
        double PenaltyAddedS = 0.0;
        double TotalPenaltyS = 0.0;
        double ChordSavingsM = 0.0;
        double EstTimeGainS = 0.0;
        double DisplayDurationS = 0.0;
        double RemainingDisplayS = 0.0;
        double TimestampS = 0.0;

        bool IsActive() const { return Verdict != EStewardVerdict::None && RemainingDisplayS > 0.0; }
        bool IsPenalty() const
        {
            return Verdict == EStewardVerdict::Penalty3s
                || Verdict == EStewardVerdict::Penalty5s
                || Verdict == EStewardVerdict::SevereCutPenalty5s;
        }
        bool IsWarning() const
        {
            return Verdict == EStewardVerdict::Warning1
                || Verdict == EStewardVerdict::Warning2
                || Verdict == EStewardVerdict::Warning3Final;
        }
        bool IsQualifyingInvalid() const
        {
            return Verdict == EStewardVerdict::QualiLapInvalid
                || Verdict == EStewardVerdict::QualiLapAndNextInvalid;
        }
    };

    struct FCarPenaltyLedger
    {
        int32 WarningCount = 0;        // Track-limit strikes accumulated (1..3 warnings, 4+ penalties)
        int32 PenaltyCount = 0;        // Total discrete time penalties assessed
        int32 NoGainOffTrackCount = 0; // Advantage-filtered 0-strike off-track excursions
        int32 SevereCutCount = 0;      // Blatant inside corner/chicane cuts (+5.0 s each)
        double TotalPenaltyS = 0.0;    // Cumulative penalty seconds added to RawFinishTimeS
        bool bCurrentLapClean = true;
        bool bNextLapInvalid = false;  // Qualifying final-300m flag
        EStewardVerdict LastVerdict = EStewardVerdict::None;

        void Reset() { *this = FCarPenaltyLedger(); }
    };

    struct FStewardTickInput
    {
        double Dt = 0.0;
        double RaceElapsedS = 0.0;
        double TrackLengthM = 0.0;
        double StationM = 0.0;             // [0, TrackLengthM) centerline station (m)
        double LateralOffsetM = 0.0;       // Signed lateral offset (+ right, - left) (m)
        double SpeedMps = 0.0;             // Forward speed (m/s)
        double TrackPreviewSpeedMps = 0.0; // Nominal pace at current station (m/s, 0 if unavailable)
        double SignedCurvatureInvM = 0.0;  // + right turn, - left turn (1/m)
        double DrivenStep2DM = 0.0;        // Actual 2D Euclidean distance traveled this tick (m)
        double MinWheelExcessM = 0.0;      // min(WheelExcessCm[0..3]) * 0.01 (m)
        int32 WheelsOutsideCount = 0;      // [0..4] wheels past legal edge (<= 2 counts as rejoined)
        double PeakGravelFraction = 0.0;   // max wheel gravel fraction [0..1]
        bool bFourWheelsOut = false;       // True when FTrackLimits reports 4-wheels-out violation
        bool bUsedTrackRecovery = false;   // True if track recovery was invoked during excursion
        bool bActive = true;               // False during start hold / menu / post-finish cooldown
    };

    // Forward wrapped station advance from EntryStationM to ExitStationM on a closed loop (m).
    double WrapForwardDeltaM(double EntryStationM, double ExitStationM, double TrackLengthM);

    const TCHAR* VerdictName(EStewardVerdict Verdict);
    FString FormatVerdictHeadline(const FStewardEvent& Event);

    // Per-car zero-heap discrete off-track excursion state machine (Player & AI parity).
    class FTrackLimitSteward
    {
    public:
        void Reset(EStewardRuleSet InRuleSet = EStewardRuleSet::RaceFiaA1);
        void NotifyTrackRecovery();
        void OnLapCompleted();
        FStewardEvent Tick(const FStewardTickInput& In);

        EStewardRuleSet GetRuleSet() const { return RuleSet; }
        EExcursionPhase GetPhase() const { return Phase; }
        const FCarPenaltyLedger& GetLedger() const { return Ledger; }
        const FStewardEvent& GetActiveBanner() const { return ActiveBanner; }

    private:
        FStewardEvent EmitEvent(EStewardVerdict Verdict, int32 StrikeNumber, double PenaltyAddedS,
            double ChordSavingsM, double EstTimeGainS, double DisplayDurationS, double TimestampS);
        FStewardEvent EvaluateRejoinVerdict(const FStewardTickInput& In);

        EStewardRuleSet RuleSet = EStewardRuleSet::RaceFiaA1;
        EExcursionPhase Phase = EExcursionPhase::OnTrack;
        FCarPenaltyLedger Ledger;
        FStewardEvent ActiveBanner;

        // Active excursion telemetry (POD, zero heap allocations).
        double EntryStationM = 0.0;
        double EntrySpeedMps = 0.0;
        double DrivenArc2DM = 0.0;
        double ExcursionDurationS = 0.0;
        double MaxExcessM = 0.0;
        double PeakGravelFrac = 0.0;
        double PreviewSpeedSumMps = 0.0;
        int32 PreviewSpeedSamples = 0;
        double RejoinAccumS = 0.0;
        double CooldownRemainingS = 0.0;
        bool bEnteredInsideCorner = false;
        bool bExcursionUsedRecovery = false;
        bool bSevereCutEvaluated = false;
        bool bQualiExcursionReported = false;
        bool bQualiNextLapReported = false;
    };
}
