#include "TourRaceRules.h"

namespace TourRaceRules
{
    double WrapForwardDeltaM(double EntryStationM, double ExitStationM, double TrackLengthM)
    {
        if (TrackLengthM <= 1.e-3) return FMath::Max(0.0, ExitStationM - EntryStationM);
        double Delta = ExitStationM - EntryStationM;
        if (Delta < -0.5 * TrackLengthM) Delta += TrackLengthM;
        else if (Delta > 0.5 * TrackLengthM) Delta -= TrackLengthM;
        return FMath::Max(0.0, Delta);
    }

    const TCHAR* VerdictName(EStewardVerdict Verdict)
    {
        switch (Verdict)
        {
            case EStewardVerdict::OffTrackNoGain:         return TEXT("OffTrackNoGain");
            case EStewardVerdict::Warning1:               return TEXT("Warning1");
            case EStewardVerdict::Warning2:               return TEXT("Warning2");
            case EStewardVerdict::Warning3Final:          return TEXT("Warning3Final");
            case EStewardVerdict::Penalty3s:              return TEXT("Penalty3s");
            case EStewardVerdict::Penalty5s:              return TEXT("Penalty5s");
            case EStewardVerdict::SevereCutPenalty5s:     return TEXT("SevereCutPenalty5s");
            case EStewardVerdict::QualiLapInvalid:        return TEXT("QualiLapInvalid");
            case EStewardVerdict::QualiLapAndNextInvalid: return TEXT("QualiLapAndNextInvalid");
            case EStewardVerdict::None:
            default:                                      return TEXT("None");
        }
    }

    FString FormatVerdictHeadline(const FStewardEvent& Event)
    {
        // Owner rule: No Chinese text anywhere on the in-race HUD (always English steward headlines).
        switch (Event.Verdict)
        {
            case EStewardVerdict::OffTrackNoGain:         return TEXT("OFF TRACK \u00B7 NO TIME GAINED");
            case EStewardVerdict::Warning1:               return TEXT("TRACK LIMIT \u00B7 1/3");
            case EStewardVerdict::Warning2:               return TEXT("TRACK LIMIT \u00B7 2/3");
            case EStewardVerdict::Warning3Final:          return TEXT("FINAL WARNING \u00B7 3/3");
            case EStewardVerdict::Penalty3s:              return TEXT("TRACK LIMIT \u00B7 +3.0s");
            case EStewardVerdict::Penalty5s:              return TEXT("TRACK LIMIT \u00B7 +5.0s");
            case EStewardVerdict::SevereCutPenalty5s:     return TEXT("CORNER CUT \u00B7 +5.0s");
            case EStewardVerdict::QualiLapInvalid:        return TEXT("LAP INVALID");
            case EStewardVerdict::QualiLapAndNextInvalid: return TEXT("NEXT LAP INVALID");
            case EStewardVerdict::None:
            default:                                      return FString();
        }
    }

    void FTrackLimitSteward::Reset(EStewardRuleSet InRuleSet)
    {
        RuleSet = InRuleSet;
        Phase = EExcursionPhase::OnTrack;
        Ledger.Reset();
        ActiveBanner = {};
        EntryStationM = 0.0;
        EntrySpeedMps = 0.0;
        DrivenArc2DM = 0.0;
        ExcursionDurationS = 0.0;
        MaxExcessM = 0.0;
        PeakGravelFrac = 0.0;
        PreviewSpeedSumMps = 0.0;
        PreviewSpeedSamples = 0;
        RejoinAccumS = 0.0;
        CooldownRemainingS = 0.0;
        bEnteredInsideCorner = false;
        bExcursionUsedRecovery = false;
        bSevereCutEvaluated = false;
        bQualiExcursionReported = false;
        bQualiNextLapReported = false;
    }

    void FTrackLimitSteward::NotifyTrackRecovery()
    {
        if (Phase == EExcursionPhase::OffTrackExcursion)
        {
            bExcursionUsedRecovery = true;
        }
    }

    void FTrackLimitSteward::OnLapCompleted()
    {
        if (RuleSet == EStewardRuleSet::Qualifying)
        {
            Ledger.bCurrentLapClean = !Ledger.bNextLapInvalid;
            Ledger.bNextLapInvalid = false;
        }
        else
        {
            Ledger.bCurrentLapClean = true;
        }
    }

    FStewardEvent FTrackLimitSteward::EmitEvent(EStewardVerdict Verdict, int32 StrikeNumber, double PenaltyAddedS,
        double ChordSavingsM, double EstTimeGainS, double DisplayDurationS, double TimestampS)
    {
        FStewardEvent Ev;
        Ev.Verdict = Verdict;
        Ev.StrikeNumber = StrikeNumber;
        Ev.PenaltyAddedS = PenaltyAddedS;
        Ev.TotalPenaltyS = Ledger.TotalPenaltyS;
        Ev.ChordSavingsM = ChordSavingsM;
        Ev.EstTimeGainS = EstTimeGainS;
        Ev.DisplayDurationS = DisplayDurationS;
        Ev.RemainingDisplayS = DisplayDurationS;
        Ev.TimestampS = TimestampS;
        Ledger.LastVerdict = Verdict;
        ActiveBanner = Ev;
        return Ev;
    }

    FStewardEvent FTrackLimitSteward::EvaluateRejoinVerdict(const FStewardTickInput& In)
    {
        const double DeltaStationM = WrapForwardDeltaM(EntryStationM, In.StationM, In.TrackLengthM);
        const double ChordSavingsM = DeltaStationM - DrivenArc2DM;
        const double MeanPreviewMps = (PreviewSpeedSamples > 0) ? (PreviewSpeedSumMps / double(PreviewSpeedSamples)) : 0.0;
        const double RefSpeedMps = FMath::Max(EntrySpeedMps, PreviewRefSpeedFactor * MeanPreviewMps);
        const double EstTimeGainS = (DeltaStationM / FMath::Max(MinRefSpeedMps, RefSpeedMps)) - ExcursionDurationS;
        const double SpeedRatio = In.SpeedMps / FMath::Max(MinRefSpeedMps, EntrySpeedMps);
        const bool bVisiblyYielding = (MeanPreviewMps > MinRefSpeedMps)
            ? (In.SpeedMps < PreviewRefSpeedFactor * MeanPreviewMps && SpeedRatio < SpeedLossRatioThreshold)
            : (SpeedRatio < SpeedLossRatioThreshold);

        Ledger.bCurrentLapClean = false;

        // Verdict 1 — Smart Advantage Filter (0 strikes, +0.0 s): never double-punish gravel traps,
        // track recovery, clear speed loss without a cut, asphalt escape-road slow-yields that lose time,
        // or non-inside off-track excursions with no time gain.
        const bool bNoTimeGained =
            bExcursionUsedRecovery
            || (PeakGravelFrac > GravelNoGainFraction)
            || (SpeedRatio < SpeedLossRatioThreshold && ChordSavingsM < SpeedLossMaxChordM)
            || (EstTimeGainS <= 0.0 && SpeedRatio < SpeedLossRatioThreshold)
            || (EstTimeGainS <= MinGainThresholdS && !bEnteredInsideCorner);
        if (bNoTimeGained)
        {
            ++Ledger.NoGainOffTrackCount;
            return EmitEvent(EStewardVerdict::OffTrackNoGain, Ledger.WarningCount, 0.0,
                ChordSavingsM, EstTimeGainS, BannerNoGainDurationS, In.RaceElapsedS);
        }

        // Verdict 2 — Blatant Inside Chicane / Apex Cut (immediate +5.0 s, bypasses warning ladder).
        // Gate chord-triggered penalties on positive time gain & non-yielding pace so asphalt escape-road
        // excursions (e.g. Monza T1/T4) where drivers lose time never draw a false +5.0 s.
        const bool bSevereChordCut = (ChordSavingsM >= SevereCutChordM) && (EstTimeGainS > 0.0) && !bVisiblyYielding;
        if (bEnteredInsideCorner && (bSevereChordCut || EstTimeGainS >= SevereCutTimeGainS))
        {
            ++Ledger.SevereCutCount;
            ++Ledger.PenaltyCount;
            Ledger.TotalPenaltyS += SevereCutPenaltyS;
            return EmitEvent(EStewardVerdict::SevereCutPenalty5s, Ledger.WarningCount, SevereCutPenaltyS,
                ChordSavingsM, EstTimeGainS, BannerPenaltyDurationS, In.RaceElapsedS);
        }

        // Verdict 3 — Standard FIA 3-Strike Warning Ladder -> +3.0 s (4th) -> +5.0 s (5th+).
        ++Ledger.WarningCount;
        if (Ledger.WarningCount == 1)
        {
            return EmitEvent(EStewardVerdict::Warning1, 1, 0.0,
                ChordSavingsM, EstTimeGainS, BannerWarningDurationS, In.RaceElapsedS);
        }
        if (Ledger.WarningCount == 2)
        {
            return EmitEvent(EStewardVerdict::Warning2, 2, 0.0,
                ChordSavingsM, EstTimeGainS, BannerWarningDurationS, In.RaceElapsedS);
        }
        if (Ledger.WarningCount == WarningStrikeLimit)
        {
            return EmitEvent(EStewardVerdict::Warning3Final, WarningStrikeLimit, 0.0,
                ChordSavingsM, EstTimeGainS, BannerWarningDurationS, In.RaceElapsedS);
        }
        if (Ledger.WarningCount == WarningStrikeLimit + 1)
        {
            ++Ledger.PenaltyCount;
            Ledger.TotalPenaltyS += FourthStrikePenaltyS;
            return EmitEvent(EStewardVerdict::Penalty3s, Ledger.WarningCount, FourthStrikePenaltyS,
                ChordSavingsM, EstTimeGainS, BannerPenaltyDurationS, In.RaceElapsedS);
        }

        ++Ledger.PenaltyCount;
        Ledger.TotalPenaltyS += FifthPlusStrikePenaltyS;
        return EmitEvent(EStewardVerdict::Penalty5s, Ledger.WarningCount, FifthPlusStrikePenaltyS,
            ChordSavingsM, EstTimeGainS, BannerPenaltyDurationS, In.RaceElapsedS);
    }

    FStewardEvent FTrackLimitSteward::Tick(const FStewardTickInput& In)
    {
        if (In.Dt > 0.0 && ActiveBanner.IsActive())
        {
            ActiveBanner.RemainingDisplayS = FMath::Max(0.0, ActiveBanner.RemainingDisplayS - In.Dt);
            if (ActiveBanner.RemainingDisplayS <= 0.0)
            {
                ActiveBanner.Verdict = EStewardVerdict::None;
            }
        }

        if (!In.bActive || In.Dt <= 0.0 || In.TrackLengthM <= 1.0)
        {
            return FStewardEvent();
        }

        const bool bBackInside = !In.bFourWheelsOut && (In.WheelsOutsideCount <= 2);

        // --- Qualifying Rule Set: Strict LAP INVALID + Final-300m NEXT LAP INVALID ---
        if (RuleSet == EStewardRuleSet::Qualifying)
        {
            if (In.bFourWheelsOut)
            {
                Ledger.bCurrentLapClean = false;
                RejoinAccumS = 0.0;
                const bool bInFinalSector = In.StationM >= (In.TrackLengthM - QualifyingFinalSectorM);
                if (bInFinalSector)
                {
                    Ledger.bNextLapInvalid = true;
                    if (!bQualiNextLapReported)
                    {
                        bQualiNextLapReported = true;
                        bQualiExcursionReported = true;
                        return EmitEvent(EStewardVerdict::QualiLapAndNextInvalid, 0, 0.0,
                            0.0, 0.0, BannerQualiInvalidS, In.RaceElapsedS);
                    }
                }
                else if (!bQualiExcursionReported)
                {
                    bQualiExcursionReported = true;
                    return EmitEvent(EStewardVerdict::QualiLapInvalid, 0, 0.0,
                        0.0, 0.0, BannerQualiInvalidS, In.RaceElapsedS);
                }
            }
            else if (bBackInside && (bQualiExcursionReported || bQualiNextLapReported))
            {
                RejoinAccumS += In.Dt;
                if (RejoinAccumS >= RejoinHysteresisS)
                {
                    bQualiExcursionReported = false;
                    bQualiNextLapReported = false;
                    RejoinAccumS = 0.0;
                }
            }
            return FStewardEvent();
        }

        // --- Race & Spectate Rule Set: FIA Option A1 Hybrid ---
        const bool bIsInsideThisTick =
            (FMath::Abs(In.SignedCurvatureInvM) >= CurvatureCornerMinInvM)
            && ((In.SignedCurvatureInvM * In.LateralOffsetM) > 0.0);

        if (Phase == EExcursionPhase::Cooldown)
        {
            CooldownRemainingS -= In.Dt;
            if (CooldownRemainingS <= 0.0)
            {
                CooldownRemainingS = 0.0;
                Phase = EExcursionPhase::OnTrack;
            }
            else
            {
                return FStewardEvent();
            }
        }

        if (Phase == EExcursionPhase::OnTrack)
        {
            if (!In.bFourWheelsOut)
            {
                return FStewardEvent();
            }
            Phase = EExcursionPhase::OffTrackExcursion;
            EntryStationM = In.StationM;
            EntrySpeedMps = In.SpeedMps;
            DrivenArc2DM = FMath::Max(0.0, In.DrivenStep2DM);
            ExcursionDurationS = In.Dt;
            MaxExcessM = FMath::Max(0.0, In.MinWheelExcessM);
            PeakGravelFrac = FMath::Clamp(In.PeakGravelFraction, 0.0, 1.0);
            PreviewSpeedSumMps = (In.TrackPreviewSpeedMps > 1.0) ? In.TrackPreviewSpeedMps : 0.0;
            PreviewSpeedSamples = (In.TrackPreviewSpeedMps > 1.0) ? 1 : 0;
            RejoinAccumS = 0.0;
            bEnteredInsideCorner = bIsInsideThisTick;
            bExcursionUsedRecovery = In.bUsedTrackRecovery;
            bSevereCutEvaluated = false;
            return FStewardEvent();
        }

        // Phase == EExcursionPhase::OffTrackExcursion
        DrivenArc2DM += FMath::Max(0.0, In.DrivenStep2DM);
        ExcursionDurationS += In.Dt;
        MaxExcessM = FMath::Max(MaxExcessM, In.MinWheelExcessM);
        PeakGravelFrac = FMath::Max(PeakGravelFrac, FMath::Clamp(In.PeakGravelFraction, 0.0, 1.0));
        bEnteredInsideCorner = bEnteredInsideCorner || bIsInsideThisTick;
        bExcursionUsedRecovery = bExcursionUsedRecovery || In.bUsedTrackRecovery;
        if (In.TrackPreviewSpeedMps > 1.0)
        {
            PreviewSpeedSumMps += In.TrackPreviewSpeedMps;
            ++PreviewSpeedSamples;
        }

        // Immediate mid-excursion blatant chicane/apex cut enforcement (>= 18.0 m chord savings on corner inside).
        // Gate on positive live time gain and non-yielding speed so drivers taking an asphalt escape road
        // (e.g. Monza T1/T4 bollard slalom) who lose time / visibly slow are not falsely penalized +5.0 s.
        if (!bSevereCutEvaluated && !bExcursionUsedRecovery && PeakGravelFrac <= GravelNoGainFraction && bEnteredInsideCorner)
        {
            const double LiveDeltaM = WrapForwardDeltaM(EntryStationM, In.StationM, In.TrackLengthM);
            const double LiveChordSavingsM = LiveDeltaM - DrivenArc2DM;
            if (LiveChordSavingsM >= SevereCutChordM)
            {
                const double MeanPreviewMps = (PreviewSpeedSamples > 0) ? (PreviewSpeedSumMps / double(PreviewSpeedSamples)) : 0.0;
                const double RefSpeedMps = FMath::Max(EntrySpeedMps, PreviewRefSpeedFactor * MeanPreviewMps);
                const double LiveGainS = (LiveDeltaM / FMath::Max(MinRefSpeedMps, RefSpeedMps)) - ExcursionDurationS;
                const double LiveSpeedRatio = In.SpeedMps / FMath::Max(MinRefSpeedMps, EntrySpeedMps);
                const bool bVisiblyYielding = (MeanPreviewMps > MinRefSpeedMps)
                    ? (In.SpeedMps < PreviewRefSpeedFactor * MeanPreviewMps && LiveSpeedRatio < SpeedLossRatioThreshold)
                    : (LiveSpeedRatio < SpeedLossRatioThreshold);
                if (LiveGainS > 0.0 && !bVisiblyYielding)
                {
                    bSevereCutEvaluated = true;
                    Ledger.bCurrentLapClean = false;
                    ++Ledger.SevereCutCount;
                    ++Ledger.PenaltyCount;
                    Ledger.TotalPenaltyS += SevereCutPenaltyS;
                    return EmitEvent(EStewardVerdict::SevereCutPenalty5s, Ledger.WarningCount, SevereCutPenaltyS,
                        LiveChordSavingsM, LiveGainS, BannerPenaltyDurationS, In.RaceElapsedS);
                }
            }
        }

        if (bBackInside)
        {
            RejoinAccumS += In.Dt;
            if (RejoinAccumS >= RejoinHysteresisS)
            {
                Phase = EExcursionPhase::Cooldown;
                CooldownRemainingS = ExcursionCooldownS;
                RejoinAccumS = 0.0;
                if (!bSevereCutEvaluated)
                {
                    return EvaluateRejoinVerdict(In);
                }
            }
        }
        else
        {
            RejoinAccumS = 0.0;
        }

        return FStewardEvent();
    }
}
