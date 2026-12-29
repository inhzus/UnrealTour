#include "TourCircuitSignals.h"
#include "Misc/Parse.h"

namespace TourCircuitSignals
{
namespace
{
    inline float SanitizeFinite(float Value, float Fallback = 0.f)
    {
        return FMath::IsFinite(Value) ? Value : Fallback;
    }

    inline float PositiveForwardDistM(float FromStationM, float ToStationM, float TrackLengthM)
    {
        if (TrackLengthM <= 1.e-3f)
        {
            return FMath::Max(0.f, ToStationM - FromStationM);
        }
        const float FromW = WrapStationM(FromStationM, TrackLengthM);
        const float ToW = WrapStationM(ToStationM, TrackLengthM);
        float Diff = ToW - FromW;
        if (Diff < 0.f)
        {
            Diff += TrackLengthM;
        }
        return Diff;
    }

    inline EFiaFlagState ClassifyCarHazardSeverity(const FCarSignalInput& Car)
    {
        if (Car.CarIndex == INDEX_NONE || Car.bStartHold || Car.bFinishedRace)
        {
            return EFiaFlagState::Off;
        }
        const float ProgressM = SanitizeFinite(Car.TotalProgressM, 0.f);
        if (ProgressM < FConfig::StartSuppressDistM)
        {
            return EFiaFlagState::Off;
        }

        if (Car.bRecovering)
        {
            return EFiaFlagState::DoubleYellow;
        }

        const float SpeedMps = FMath::Max(0.f, SanitizeFinite(Car.SpeedMps, 0.f));
        const float RefSpeedMps = FMath::Max(0.f, SanitizeFinite(Car.RefSpeedMps, 0.f));
        const float RefAccelMps2 = SanitizeFinite(Car.RefAccelMps2, 0.f);
        const float AbsCurv = FMath::Abs(SanitizeFinite(Car.AbsCurvatureInvM, 0.f));

        const bool bNormalCornerBraking =
            (SpeedMps >= FConfig::NormalCornerMinSpeedMps)
            && (RefAccelMps2 < FConfig::NormalCornerBrakeAccelMps2 || AbsCurv > FConfig::NormalCornerCurvInvM);
        if (bNormalCornerBraking)
        {
            return EFiaFlagState::Off;
        }

        if (RefSpeedMps > 0.f)
        {
            if (RefSpeedMps >= FConfig::DoubleYellowMinRefSpeedMps && SpeedMps < FConfig::DoubleYellowStopSpeedMps)
            {
                return EFiaFlagState::DoubleYellow;
            }
            if (RefSpeedMps >= FConfig::YellowMinRefSpeedMps
                && SpeedMps < FConfig::YellowSlowSpeedRatio * RefSpeedMps
                && SpeedMps < FConfig::YellowMaxSpeedMps)
            {
                return EFiaFlagState::Yellow;
            }
            if (SpeedMps < FConfig::StalledSpeedMps)
            {
                return EFiaFlagState::Yellow;
            }
            return EFiaFlagState::Off;
        }

        // Fallback when no speed plan is available: near-stopped cars on track still raise a hazard.
        if (SpeedMps < FConfig::StalledSpeedMps)
        {
            return EFiaFlagState::DoubleYellow;
        }
        if (SpeedMps < FConfig::DoubleYellowStopSpeedMps)
        {
            return EFiaFlagState::Yellow;
        }
        return EFiaFlagState::Off;
    }

    inline int32 FindOrAllocateDebounceSlot(FEvaluatorState& State, int32 CarIndex)
    {
        int32 FreeIdx = INDEX_NONE;
        for (int32 I = 0; I < MaxTrackedCars; ++I)
        {
            if (State.CarDebounces[I].CarIndex == CarIndex)
            {
                return I;
            }
            if (FreeIdx == INDEX_NONE && State.CarDebounces[I].CarIndex == INDEX_NONE)
            {
                FreeIdx = I;
            }
        }
        if (FreeIdx != INDEX_NONE)
        {
            State.CarDebounces[FreeIdx] = FCarHazardDebounce{};
            State.CarDebounces[FreeIdx].CarIndex = CarIndex;
            return FreeIdx;
        }
        // Fallback: reclaim first inactive slot if >16 distinct car indices were ever observed.
        for (int32 I = 0; I < MaxTrackedCars; ++I)
        {
            if (!State.CarDebounces[I].bActive)
            {
                State.CarDebounces[I] = FCarHazardDebounce{};
                State.CarDebounces[I].CarIndex = CarIndex;
                return I;
            }
        }
        return INDEX_NONE;
    }

    inline bool IsHazardHigherPriority(
        const FTrackHazardZone& A,
        const FTrackHazardZone& B,
        float FocusStationM,
        float TrackLengthM)
    {
        if (A.Severity != B.Severity)
        {
            return uint8(A.Severity) > uint8(B.Severity);
        }
        const float DistA = PositiveForwardDistM(FocusStationM, A.StationM, TrackLengthM);
        const float DistB = PositiveForwardDistM(FocusStationM, B.StationM, TrackLengthM);
        if (!FMath::IsNearlyEqual(DistA, DistB, 1.e-3f))
        {
            return DistA < DistB;
        }
        return A.SourceCarIndex < B.SourceCarIndex;
    }

    inline EFiaFlagState EvaluateHazardFlagAtPoint(
        const FLiveCircuitSignalSnapshot& Snapshot,
        float QueryStationM,
        uint8 QuerySectorIndex,
        int32 ExcludeSourceCarIndex,
        uint8* OutHazardSector1Based = nullptr)
    {
        EFiaFlagState BestFlag = EFiaFlagState::Off;
        uint8 BestSector1Based = 0;
        float BestUpstreamDist = TNumericLimits<float>::Max();

        const int32 Count = FMath::Clamp(int32(Snapshot.ActiveHazardCount), 0, MaxActiveHazards);
        for (int32 I = 0; I < Count; ++I)
        {
            const FTrackHazardZone& H = Snapshot.Hazards[I];
            if (H.Severity != EFiaFlagState::Yellow && H.Severity != EFiaFlagState::DoubleYellow)
            {
                continue;
            }
            if (ExcludeSourceCarIndex != INDEX_NONE && H.SourceCarIndex == ExcludeSourceCarIndex)
            {
                continue;
            }

            // Positive Delta = hazard is ahead of query point (query is upstream of hazard).
            // Negative Delta = hazard is behind query point (query is downstream of hazard).
            const float Delta = WrapSignedDeltaM(QueryStationM, H.StationM, Snapshot.TrackLengthM);
            const bool bInLocalZone = (Delta >= -H.DownstreamClearM) && (Delta <= H.UpstreamWarnM);
            const bool bSameSectorUpstream = (QuerySectorIndex == H.SectorIndex) && (Delta > H.UpstreamWarnM);

            EFiaFlagState Candidate = EFiaFlagState::Off;
            if (bInLocalZone)
            {
                Candidate = H.Severity;
            }
            else if (bSameSectorUpstream)
            {
                // Upstream approach within the same sector shows single Yellow warning;
                // DoubleYellow escalates inside the 350 m local incident zone.
                Candidate = EFiaFlagState::Yellow;
            }
            else
            {
                continue;
            }

            const float DistKey = FMath::Max(0.f, Delta);
            if (uint8(Candidate) > uint8(BestFlag)
                || (Candidate == BestFlag && DistKey < BestUpstreamDist))
            {
                BestFlag = Candidate;
                BestSector1Based = uint8(FMath::Clamp(int32(H.SectorIndex) + 1, 1, SectorCount));
                BestUpstreamDist = DistKey;
            }
        }

        if (OutHazardSector1Based)
        {
            *OutHazardSector1Based = (BestFlag != EFiaFlagState::Off) ? BestSector1Based : 0;
        }
        return BestFlag;
    }

    inline bool EvaluateFocusBlueFlag(
        FEvaluatorState& State,
        const FEvaluationInput& Input,
        float SafeTrackLengthM)
    {
        if (!Input.bMultiCarSession || !Input.Cars || Input.NumCars <= 1)
        {
            State.bPrevFocusBlueFlag = false;
            State.BlueFlagLeaderCarIndex = INDEX_NONE;
            return false;
        }

        const FCarSignalInput* FocusCar = nullptr;
        for (int32 I = 0; I < Input.NumCars; ++I)
        {
            if (Input.Cars[I].CarIndex == Input.FocusCarIndex)
            {
                FocusCar = &Input.Cars[I];
                break;
            }
        }
        if (!FocusCar || FocusCar->bFinishedRace || FocusCar->bStartHold)
        {
            State.bPrevFocusBlueFlag = false;
            State.BlueFlagLeaderCarIndex = INDEX_NONE;
            return false;
        }

        float BestAbsDs = TNumericLimits<float>::Max();
        int32 BestLeaderIdx = INDEX_NONE;

        for (int32 I = 0; I < Input.NumCars; ++I)
        {
            const FCarSignalInput& Other = Input.Cars[I];
            if (Other.CarIndex == FocusCar->CarIndex || Other.CarIndex == INDEX_NONE
                || Other.bRecovering || Other.bStartHold || Other.bFinishedRace)
            {
                continue;
            }

            const bool bRaceBlue = !Input.bQualifyingMode
                && ((FocusCar->LapsBehind > Other.LapsBehind)
                    || (SafeTrackLengthM > 1.f
                        && (SanitizeFinite(Other.TotalProgressM) - SanitizeFinite(FocusCar->TotalProgressM))
                            >= FConfig::BlueFlagLappedProgressRatio * SafeTrackLengthM));
            const bool bQualiBlue = Input.bQualifyingMode
                && (!FocusCar->bOnTimedFlyingLap && Other.bOnTimedFlyingLap);

            if (!bRaceBlue && !bQualiBlue)
            {
                continue;
            }

            // Negative Ds means faster car (Other) is behind FocusCar approaching.
            const float Ds = WrapSignedDeltaM(FocusCar->StationM, Other.StationM, SafeTrackLengthM);
            const float CombLen = FMath::Max(1.0f, SanitizeFinite(FocusCar->HalfLengthM, 2.3f))
                + FMath::Max(1.0f, SanitizeFinite(Other.HalfLengthM, 2.3f));
            const float GapM = FMath::Abs(Ds) - CombLen;
            const float MaxApproachM = bQualiBlue
                ? FConfig::BlueFlagQualiApproachDistM
                : FConfig::BlueFlagApproachDistM;
            const bool bWasActiveForLeader = State.bPrevFocusBlueFlag
                && (State.BlueFlagLeaderCarIndex == Other.CarIndex);

            const bool bApproachingBehind = (Ds <= 0.f && GapM <= MaxApproachM);
            const bool bSideBySide = (FMath::Abs(Ds) <= CombLen + FConfig::BlueFlagSideBySideMarginM);
            const bool bJustPassedHold = (bWasActiveForLeader && Ds > 0.f && GapM < FConfig::BlueFlagClearAheadDistM);

            if (bApproachingBehind || bSideBySide || bJustPassedHold)
            {
                const float AbsDs = FMath::Abs(Ds);
                if (AbsDs < BestAbsDs)
                {
                    BestAbsDs = AbsDs;
                    BestLeaderIdx = Other.CarIndex;
                }
            }
        }

        State.bPrevFocusBlueFlag = (BestLeaderIdx != INDEX_NONE);
        State.BlueFlagLeaderCarIndex = BestLeaderIdx;
        return State.bPrevFocusBlueFlag;
    }
} // namespace

float WrapStationM(float StationM, float TrackLengthM)
{
    const float SafeS = SanitizeFinite(StationM, 0.f);
    const float SafeLen = SanitizeFinite(TrackLengthM, 0.f);
    if (SafeLen <= 1.e-3f)
    {
        return FMath::Max(0.f, SafeS);
    }
    float Wrapped = FMath::Fmod(SafeS, SafeLen);
    if (Wrapped < 0.f)
    {
        Wrapped += SafeLen;
    }
    return Wrapped;
}

float WrapSignedDeltaM(float FromStationM, float ToStationM, float TrackLengthM)
{
    const float SafeFrom = SanitizeFinite(FromStationM, 0.f);
    const float SafeTo = SanitizeFinite(ToStationM, 0.f);
    const float SafeLen = SanitizeFinite(TrackLengthM, 0.f);
    if (SafeLen <= 1.e-3f)
    {
        return SafeTo - SafeFrom;
    }
    float Delta = WrapStationM(SafeTo, SafeLen) - WrapStationM(SafeFrom, SafeLen);
    const float HalfLen = 0.5f * SafeLen;
    if (Delta > HalfLen)
    {
        Delta -= SafeLen;
    }
    else if (Delta < -HalfLen)
    {
        Delta += SafeLen;
    }
    return Delta;
}

uint8 ResolveSectorIndex(float StationM, float TrackLengthM, const float (&SectorFractions)[2])
{
    const float SafeLen = SanitizeFinite(TrackLengthM, 0.f);
    if (SafeLen <= 1.e-3f)
    {
        return 0;
    }
    const float S1 = FMath::Clamp(SanitizeFinite(SectorFractions[0], 0.30f), 0.05f, 0.90f);
    const float S2 = FMath::Clamp(SanitizeFinite(SectorFractions[1], 0.70f), S1 + 0.05f, 0.95f);
    const float Frac = WrapStationM(StationM, SafeLen) / SafeLen;
    if (Frac < S1)
    {
        return 0;
    }
    if (Frac < S2)
    {
        return 1;
    }
    return 2;
}

EWindSpeedTier ClassifyWindTier(float WindSpeedMps)
{
    const float SafeSpeed = FMath::Max(0.f, SanitizeFinite(WindSpeedMps, 0.f));
    if (SafeSpeed < FConfig::WindCalmMaxMps)
    {
        return EWindSpeedTier::Calm;
    }
    if (SafeSpeed < FConfig::WindModerateMaxMps)
    {
        return EWindSpeedTier::Moderate;
    }
    if (SafeSpeed < FConfig::WindStrongMaxMps)
    {
        return EWindSpeedTier::Strong;
    }
    return EWindSpeedTier::Gale;
}

float GetWindsockDroopPitchDeg(EWindSpeedTier Tier)
{
    switch (Tier)
    {
        case EWindSpeedTier::Gale:     return FConfig::WindsockDroopGaleDeg;
        case EWindSpeedTier::Strong:   return FConfig::WindsockDroopStrongDeg;
        case EWindSpeedTier::Moderate: return FConfig::WindsockDroopModerateDeg;
        case EWindSpeedTier::Calm:
        default:                       return FConfig::WindsockDroopCalmDeg;
    }
}

float ComputeWindYawDeg(FVector2f WindWorldMps)
{
    const float X = SanitizeFinite(WindWorldMps.X, 0.f);
    const float Y = SanitizeFinite(WindWorldMps.Y, 0.f);
    if (X * X + Y * Y <= 1.e-8f)
    {
        return 0.f;
    }
    return FMath::RadiansToDegrees(FMath::Atan2(Y, X));
}

bool ShouldFreezeForCommandLine(const TCHAR* CmdLine)
{
    if (!CmdLine)
    {
        return false;
    }
    return FParse::Param(CmdLine, TEXT("TourStability"))
        || FParse::Param(CmdLine, TEXT("TourSequence"));
}

const TCHAR* FlagStateName(EFiaFlagState State)
{
    switch (State)
    {
        case EFiaFlagState::Off:             return TEXT("Off");
        case EFiaFlagState::Green:           return TEXT("Green");
        case EFiaFlagState::Yellow:          return TEXT("Yellow");
        case EFiaFlagState::DoubleYellow:    return TEXT("DoubleYellow");
        case EFiaFlagState::SurfaceSlippery: return TEXT("SurfaceSlippery");
        case EFiaFlagState::Blue:            return TEXT("Blue");
        case EFiaFlagState::Checkered:       return TEXT("Checkered");
        case EFiaFlagState::White:           return TEXT("White");
        default:                             return TEXT("Unknown");
    }
}

void UpdateLiveSignals(
    FEvaluatorState& State,
    const FEvaluationInput& Input,
    FLiveCircuitSignalSnapshot& OutSnapshot)
{
    OutSnapshot = FLiveCircuitSignalSnapshot{};
    const float StepDt = FMath::Clamp(SanitizeFinite(Input.Dt, 0.f), 0.f, FConfig::MaxStepDtS);
    const float SafeTrackLengthM = FMath::Max(0.f, SanitizeFinite(Input.TrackLengthM, 0.f));
    const float SafeFocusStationM = WrapStationM(Input.FocusCarStationM, SafeTrackLengthM);

    OutSnapshot.bInMenuShowcase = Input.bInMenuShowcase;
    OutSnapshot.bRenderStabilityFreeze = Input.bRenderStabilityFreeze || Input.bInMenuShowcase;
    OutSnapshot.TrackLengthM = SafeTrackLengthM;
    OutSnapshot.FocusCarStationM = SafeFocusStationM;
    OutSnapshot.PitExitLight = EPitExitLightState::Off;
    OutSnapshot.bValid = true;

    // 0. Populate live P1-P3 timing tower order & current leader lap from Input.Cars (zero heap alloc).
    if (Input.bInMenuShowcase)
    {
        for (int32 K = 0; K < FConfig::TimingTowerPodiumSlots; ++K)
        {
            OutSnapshot.LeaderCarNumbers[K] = 0;
        }
        OutSnapshot.CurrentLap = 0;
        OutSnapshot.TotalLaps = 0;
        OutSnapshot.bHasLiveTimingOrder = false;
    }
    else if (Input.Cars && Input.NumCars > 0)
    {
        struct FOrderEntry
        {
            int32 CarIndex = INDEX_NONE;
            float ProgressM = 0.f;
        };
        FOrderEntry Entries[MaxTrackedCars] = {};
        int32 ValidCount = 0;
        const int32 ScanCount = FMath::Min(Input.NumCars, MaxTrackedCars);
        for (int32 I = 0; I < ScanCount; ++I)
        {
            if (Input.Cars[I].CarIndex == INDEX_NONE)
            {
                continue;
            }
            Entries[ValidCount].CarIndex = Input.Cars[I].CarIndex;
            Entries[ValidCount].ProgressM = SanitizeFinite(Input.Cars[I].TotalProgressM, 0.f);
            ++ValidCount;
        }
        // Deterministic insertion sort descending by TotalProgressM, tie-break ascending by CarIndex.
        for (int32 I = 1; I < ValidCount; ++I)
        {
            const FOrderEntry Key = Entries[I];
            int32 J = I - 1;
            while (J >= 0 && (Entries[J].ProgressM < Key.ProgressM
                || (FMath::IsNearlyEqual(Entries[J].ProgressM, Key.ProgressM, 1.e-3f)
                    && Entries[J].CarIndex > Key.CarIndex)))
            {
                Entries[J + 1] = Entries[J];
                --J;
            }
            Entries[J + 1] = Key;
        }

        for (int32 K = 0; K < FConfig::TimingTowerPodiumSlots; ++K)
        {
            OutSnapshot.LeaderCarNumbers[K] = (K < ValidCount)
                ? uint8(FMath::Clamp(Entries[K].CarIndex + 1, 1, 99))
                : 0;
        }
        if (ValidCount > 0)
        {
            const float LeadProgressM = FMath::Max(0.f, Entries[0].ProgressM);
            const int32 ComputedLap = (SafeTrackLengthM > 1.f)
                ? (FMath::FloorToInt(LeadProgressM / SafeTrackLengthM) + 1)
                : 1;
            OutSnapshot.CurrentLap = uint8(FMath::Clamp(ComputedLap, 1, 99));
            OutSnapshot.bHasLiveTimingOrder = true;
        }
        else
        {
            OutSnapshot.LeaderCarNumbers[0] = 1;
            OutSnapshot.CurrentLap = 1;
            OutSnapshot.bHasLiveTimingOrder = false;
        }
    }
    else
    {
        OutSnapshot.LeaderCarNumbers[0] = 1;
        OutSnapshot.LeaderCarNumbers[1] = 0;
        OutSnapshot.LeaderCarNumbers[2] = 0;
        OutSnapshot.CurrentLap = 1;
        OutSnapshot.bHasLiveTimingOrder = false;
    }

    // 1. Unified 2 Hz blink cadence & RenderStability freeze protection.
    if (OutSnapshot.bRenderStabilityFreeze)
    {
        OutSnapshot.BlinkPhase01 = FConfig::BlinkHighValue;
    }
    else
    {
        State.BlinkClockS = FMath::Fmod(State.BlinkClockS + StepDt, FConfig::BlinkPeriodS);
        OutSnapshot.BlinkPhase01 = (State.BlinkClockS < 0.5f * FConfig::BlinkPeriodS)
            ? FConfig::BlinkHighValue
            : FConfig::BlinkLowValue;
    }

    // 2. Live wind field (1:1 shared with Physics 1.6 FTourWeatherRuntimeTelemetry) + freeze lock.
    {
        const FVector2f CleanWindVec(
            SanitizeFinite(Input.WindWorldMps.X, 0.f),
            SanitizeFinite(Input.WindWorldMps.Y, 0.f));
        const float VecLen = CleanWindVec.Size();
        const float InputSpeed = FMath::Max(0.f, SanitizeFinite(Input.WindSpeedMps, 0.f));
        const float LiveSpeed = (VecLen > 1.e-4f) ? VecLen : InputSpeed;
        const float LiveYaw = (VecLen > 1.e-4f) ? ComputeWindYawDeg(CleanWindVec) : 0.f;
        const float LiveGust = FMath::Clamp(SanitizeFinite(Input.WindGustAlpha, 0.f), 0.f, 1.f);
        const EWindSpeedTier LiveTier = ClassifyWindTier(LiveSpeed);

        if (OutSnapshot.bRenderStabilityFreeze)
        {
            if (!State.bHasFrozenWind)
            {
                State.FrozenWindWorldMps = CleanWindVec;
                State.FrozenWindSpeedMps = LiveSpeed;
                State.FrozenWindYawDeg = LiveYaw;
                State.FrozenWindGustAlpha = LiveGust;
                State.FrozenWindTier = LiveTier;
                State.bHasFrozenWind = true;
            }
            OutSnapshot.WindWorldMps = State.FrozenWindWorldMps;
            OutSnapshot.WindSpeedMps = State.FrozenWindSpeedMps;
            OutSnapshot.WindYawDeg = State.FrozenWindYawDeg;
            OutSnapshot.WindGustAlpha = State.FrozenWindGustAlpha;
            OutSnapshot.WindTier = State.FrozenWindTier;
        }
        else
        {
            OutSnapshot.WindWorldMps = CleanWindVec;
            OutSnapshot.WindSpeedMps = LiveSpeed;
            OutSnapshot.WindYawDeg = LiveYaw;
            OutSnapshot.WindGustAlpha = LiveGust;
            OutSnapshot.WindTier = LiveTier;

            State.FrozenWindWorldMps = CleanWindVec;
            State.FrozenWindSpeedMps = LiveSpeed;
            State.FrozenWindYawDeg = LiveYaw;
            State.FrozenWindGustAlpha = LiveGust;
            State.FrozenWindTier = LiveTier;
            State.bHasFrozenWind = true;
        }
    }

    // 3. Standing-start gantry state (pure FIA lights-out alignment, zero HUD "GO" text).
    OutSnapshot.StartPhase = Input.StartSequence.Phase;
    if (Input.bInMenuShowcase)
    {
        OutSnapshot.LitRedPods = 0;
        OutSnapshot.bGantryGreenLit = false;
        OutSnapshot.bStartHoldActive = false;
    }
    else if (Input.StartSequence.IsHoldActive())
    {
        OutSnapshot.LitRedPods = uint8(FMath::Clamp(Input.StartSequence.LitRedLights, 0, FConfig::PodCount));
        OutSnapshot.bGantryGreenLit = false;
        OutSnapshot.bStartHoldActive = true;
    }
    else
    {
        OutSnapshot.LitRedPods = 0;
        OutSnapshot.bStartHoldActive = false;
        const bool bPostStandingStart = Input.StartSequence.bEnabled
            && (Input.StartSequence.ElapsedS >= TourStart::FStartSequenceConfig::TotalHoldDurationS);
        const bool bInstantGreenLaunch = !Input.StartSequence.bEnabled && Input.bAllowInstantGreenPulse;
        OutSnapshot.bGantryGreenLit = (bPostStandingStart || bInstantGreenLaunch)
            && FMath::IsFinite(Input.StartSequence.RaceElapsedS)
            && Input.StartSequence.RaceElapsedS >= 0.0
            && Input.StartSequence.RaceElapsedS < double(FConfig::GantryGreenHoldS);
    }

    // 4. Dry-to-Wet slippery surface transition detection.
    State.SlipperyToastRemainS = FMath::Max(0.f, State.SlipperyToastRemainS - StepDt);
    State.SlipperyPanelRemainS = FMath::Max(0.f, State.SlipperyPanelRemainS - StepDt);

    const ETourTrackWetnessTier WetTier = TourAtmosphere::ClassifyTrackWetness(
        SanitizeFinite(Input.TrackWetness01, 0.f),
        SanitizeFinite(Input.WaterDepthMm, 0.f));
    if (!State.bWetnessTierSeeded)
    {
        State.PrevWetnessTier = WetTier;
        State.bWetnessTierSeeded = true;
    }
    else
    {
        if (State.PrevWetnessTier == ETourTrackWetnessTier::Dry && WetTier != ETourTrackWetnessTier::Dry)
        {
            State.SlipperyToastRemainS = FConfig::SlipperyToastDurationS;
            State.SlipperyPanelRemainS = FConfig::SlipperyPanelDurationS;
        }
        else if (WetTier == ETourTrackWetnessTier::Dry)
        {
            State.SlipperyPanelRemainS = 0.f;
        }
        State.PrevWetnessTier = WetTier;
    }
    OutSnapshot.bTrackSoaked = (WetTier == ETourTrackWetnessTier::Soaked);
    OutSnapshot.SlipperyPanelRemainS = (Input.bInMenuShowcase || OutSnapshot.bStartHoldActive)
        ? 0.f
        : State.SlipperyPanelRemainS;

    // 5. Menu showcase or standing-start red-light hold forces all trackside panels & HUD flags Off.
    if (Input.bInMenuShowcase || OutSnapshot.bStartHoldActive)
    {
        for (int32 I = 0; I < MaxTrackedCars; ++I)
        {
            State.CarDebounces[I] = FCarHazardDebounce{};
        }
        State.bHadActiveYellowForFocus = false;
        State.GreenClearToastRemainS = 0.f;
        State.bPrevFocusBlueFlag = false;
        State.BlueFlagLeaderCarIndex = INDEX_NONE;

        OutSnapshot.GlobalFlag = EFiaFlagState::Off;
        for (int32 S = 0; S < SectorCount; ++S)
        {
            OutSnapshot.SectorFlags[S] = EFiaFlagState::Off;
        }
        OutSnapshot.FocusCarFlag = EFiaFlagState::Off;
        OutSnapshot.FocusCarFlagSector = 0;
        OutSnapshot.SlipperyToastRemainS = 0.f;
        OutSnapshot.GreenClearToastRemainS = 0.f;
        OutSnapshot.bFocusCarBlueFlag = false;
        OutSnapshot.bFinalLapActive = false;
        OutSnapshot.PitExitLight = ResolvePitExitLightState(OutSnapshot);
        return;
    }

    // 6. Checkered finish overrides all racing flags cleanly.
    if (Input.bCheckeredActive)
    {
        for (int32 I = 0; I < MaxTrackedCars; ++I)
        {
            State.CarDebounces[I] = FCarHazardDebounce{};
        }
        State.bHadActiveYellowForFocus = false;
        State.GreenClearToastRemainS = 0.f;
        State.bPrevFocusBlueFlag = false;
        State.BlueFlagLeaderCarIndex = INDEX_NONE;

        OutSnapshot.GlobalFlag = EFiaFlagState::Checkered;
        for (int32 S = 0; S < SectorCount; ++S)
        {
            OutSnapshot.SectorFlags[S] = EFiaFlagState::Checkered;
        }
        OutSnapshot.FocusCarFlag = EFiaFlagState::Checkered;
        OutSnapshot.FocusCarFlagSector = 0;
        OutSnapshot.SlipperyToastRemainS = 0.f;
        OutSnapshot.GreenClearToastRemainS = 0.f;
        OutSnapshot.bFocusCarBlueFlag = false;
        OutSnapshot.bFinalLapActive = false;
        OutSnapshot.PitExitLight = ResolvePitExitLightState(OutSnapshot);
        return;
    }

    OutSnapshot.bFinalLapActive = Input.bFinalLapActive;

    // 7. Multi-car accident Yellow / DoubleYellow detection with 0.45 s trigger dwell & 2.0 s release hysteresis.
    if (!Input.bMultiCarSession || !Input.Cars || Input.NumCars <= 1)
    {
        for (int32 I = 0; I < MaxTrackedCars; ++I)
        {
            State.CarDebounces[I] = FCarHazardDebounce{};
        }
    }
    else
    {
        bool bSeenSlot[MaxTrackedCars] = {};
        for (int32 I = 0; I < Input.NumCars; ++I)
        {
            const FCarSignalInput& Car = Input.Cars[I];
            if (Car.CarIndex == INDEX_NONE)
            {
                continue;
            }
            const int32 SlotIdx = FindOrAllocateDebounceSlot(State, Car.CarIndex);
            if (SlotIdx == INDEX_NONE)
            {
                continue;
            }
            bSeenSlot[SlotIdx] = true;
            FCarHazardDebounce& Slot = State.CarDebounces[SlotIdx];

            const EFiaFlagState RawSeverity = ClassifyCarHazardSeverity(Car);
            if (RawSeverity != EFiaFlagState::Off)
            {
                Slot.LastStationM = WrapStationM(Car.StationM, SafeTrackLengthM);
                Slot.LastSectorIndex = ResolveSectorIndex(Slot.LastStationM, SafeTrackLengthM, Input.SectorFractions);
                if (!Slot.bActive)
                {
                    Slot.TriggerDwellS += StepDt;
                    if (Slot.TriggerDwellS >= FConfig::YellowTriggerDwellS - 1.e-5f)
                    {
                        Slot.bActive = true;
                        Slot.LatchedSeverity = RawSeverity;
                        Slot.ReleaseRemainS = FConfig::YellowReleaseHoldS;
                    }
                }
                else
                {
                    if (uint8(RawSeverity) > uint8(Slot.LatchedSeverity))
                    {
                        Slot.LatchedSeverity = RawSeverity;
                    }
                    Slot.ReleaseRemainS = FConfig::YellowReleaseHoldS;
                }
            }
            else
            {
                if (!Slot.bActive)
                {
                    Slot.TriggerDwellS = 0.f;
                }
                else
                {
                    Slot.ReleaseRemainS -= StepDt;
                    if (Slot.ReleaseRemainS <= 1.e-5f)
                    {
                        Slot.bActive = false;
                        Slot.LatchedSeverity = EFiaFlagState::Off;
                        Slot.TriggerDwellS = 0.f;
                        Slot.ReleaseRemainS = 0.f;
                    }
                }
            }
        }

        // Decay any previously tracked car no longer present in Input.Cars.
        for (int32 SlotIdx = 0; SlotIdx < MaxTrackedCars; ++SlotIdx)
        {
            if (bSeenSlot[SlotIdx] || State.CarDebounces[SlotIdx].CarIndex == INDEX_NONE)
            {
                continue;
            }
            FCarHazardDebounce& Slot = State.CarDebounces[SlotIdx];
            if (!Slot.bActive)
            {
                Slot = FCarHazardDebounce{};
            }
            else
            {
                Slot.ReleaseRemainS -= StepDt;
                if (Slot.ReleaseRemainS <= 1.e-5f)
                {
                    Slot = FCarHazardDebounce{};
                }
            }
        }
    }

    // Count active hazards per sector (same sector >= 2 hazards escalates to DoubleYellow).
    int32 SectorHazardCounts[SectorCount] = {};
    for (int32 SlotIdx = 0; SlotIdx < MaxTrackedCars; ++SlotIdx)
    {
        const FCarHazardDebounce& Slot = State.CarDebounces[SlotIdx];
        if (Slot.bActive && Slot.LastSectorIndex < SectorCount)
        {
            ++SectorHazardCounts[Slot.LastSectorIndex];
        }
    }

    // Collect up to MaxActiveHazards sorted by severity & proximity ahead of focus car.
    uint8 HazardCount = 0;
    for (int32 SlotIdx = 0; SlotIdx < MaxTrackedCars; ++SlotIdx)
    {
        const FCarHazardDebounce& Slot = State.CarDebounces[SlotIdx];
        if (!Slot.bActive)
        {
            continue;
        }

        FTrackHazardZone Zone;
        Zone.StationM = Slot.LastStationM;
        Zone.UpstreamWarnM = FConfig::HazardUpstreamWarnM;
        Zone.DownstreamClearM = FConfig::HazardDownstreamClearM;
        Zone.SectorIndex = Slot.LastSectorIndex;
        Zone.Severity = (Slot.LastSectorIndex < SectorCount && SectorHazardCounts[Slot.LastSectorIndex] >= 2)
            ? EFiaFlagState::DoubleYellow
            : Slot.LatchedSeverity;
        Zone.SourceCarIndex = Slot.CarIndex;

        if (HazardCount < MaxActiveHazards)
        {
            OutSnapshot.Hazards[HazardCount++] = Zone;
        }
        else if (IsHazardHigherPriority(Zone, OutSnapshot.Hazards[MaxActiveHazards - 1], SafeFocusStationM, SafeTrackLengthM))
        {
            OutSnapshot.Hazards[MaxActiveHazards - 1] = Zone;
        }
        else
        {
            continue;
        }

        for (int32 K = int32(HazardCount) - 1; K > 0; --K)
        {
            if (IsHazardHigherPriority(OutSnapshot.Hazards[K], OutSnapshot.Hazards[K - 1], SafeFocusStationM, SafeTrackLengthM))
            {
                Swap(OutSnapshot.Hazards[K], OutSnapshot.Hazards[K - 1]);
            }
            else
            {
                break;
            }
        }
    }
    OutSnapshot.ActiveHazardCount = HazardCount;

    // 8. Sector & Global FIA flag aggregation.
    const bool bSlipperyPanelsNow = (OutSnapshot.SlipperyPanelRemainS > 0.f) || OutSnapshot.bTrackSoaked;
    const EFiaFlagState BaseTrackFlag = bSlipperyPanelsNow
        ? EFiaFlagState::SurfaceSlippery
        : EFiaFlagState::Green;

    for (int32 S = 0; S < SectorCount; ++S)
    {
        OutSnapshot.SectorFlags[S] = BaseTrackFlag;
    }
    for (int32 I = 0; I < int32(HazardCount); ++I)
    {
        const FTrackHazardZone& H = OutSnapshot.Hazards[I];
        if (H.SectorIndex < SectorCount)
        {
            const EFiaFlagState Cur = OutSnapshot.SectorFlags[H.SectorIndex];
            if (Cur != EFiaFlagState::DoubleYellow)
            {
                if (H.Severity == EFiaFlagState::DoubleYellow || Cur != EFiaFlagState::Yellow)
                {
                    OutSnapshot.SectorFlags[H.SectorIndex] = H.Severity;
                }
            }
        }
    }

    EFiaFlagState Global = BaseTrackFlag;
    for (int32 S = 0; S < SectorCount; ++S)
    {
        const EFiaFlagState SF = OutSnapshot.SectorFlags[S];
        if (SF == EFiaFlagState::DoubleYellow)
        {
            Global = EFiaFlagState::DoubleYellow;
            break;
        }
        if (SF == EFiaFlagState::Yellow)
        {
            Global = EFiaFlagState::Yellow;
        }
    }
    OutSnapshot.GlobalFlag = Global;

    // 9. Blue flag evaluation for focus car.
    OutSnapshot.bFocusCarBlueFlag = EvaluateFocusBlueFlag(State, Input, SafeTrackLengthM);

    // 10. Focus-car HUD flag resolution & green-clear toast hysteresis.
    const uint8 FocusSector = ResolveSectorIndex(SafeFocusStationM, SafeTrackLengthM, Input.SectorFractions);
    uint8 FocusYellowSector1Based = 0;
    const EFiaFlagState FocusYellowFlag = EvaluateHazardFlagAtPoint(
        OutSnapshot, SafeFocusStationM, FocusSector, Input.FocusCarIndex, &FocusYellowSector1Based);
    const bool bFocusInYellow =
        (FocusYellowFlag == EFiaFlagState::Yellow || FocusYellowFlag == EFiaFlagState::DoubleYellow);

    if (bFocusInYellow)
    {
        State.GreenClearToastRemainS = 0.f;
    }
    else
    {
        if (State.bHadActiveYellowForFocus)
        {
            State.GreenClearToastRemainS = FConfig::GreenClearToastS;
        }
        else
        {
            State.GreenClearToastRemainS = FMath::Max(0.f, State.GreenClearToastRemainS - StepDt);
        }
    }
    State.bHadActiveYellowForFocus = bFocusInYellow;

    OutSnapshot.SlipperyToastRemainS = State.SlipperyToastRemainS;
    OutSnapshot.GreenClearToastRemainS = State.GreenClearToastRemainS;

    if (bFocusInYellow)
    {
        OutSnapshot.FocusCarFlag = FocusYellowFlag;
        OutSnapshot.FocusCarFlagSector = FocusYellowSector1Based;
    }
    else if (OutSnapshot.bFocusCarBlueFlag)
    {
        OutSnapshot.FocusCarFlag = EFiaFlagState::Blue;
        OutSnapshot.FocusCarFlagSector = 0;
    }
    else if (OutSnapshot.SlipperyToastRemainS > 0.f)
    {
        OutSnapshot.FocusCarFlag = EFiaFlagState::SurfaceSlippery;
        OutSnapshot.FocusCarFlagSector = 0;
    }
    else if (OutSnapshot.GreenClearToastRemainS > 0.f)
    {
        OutSnapshot.FocusCarFlag = EFiaFlagState::Green;
        OutSnapshot.FocusCarFlagSector = 0;
    }
    else
    {
        OutSnapshot.FocusCarFlag = EFiaFlagState::Off;
        OutSnapshot.FocusCarFlagSector = 0;
    }

    // 11. Pit-exit status light state (consumes checkered & pit-exit hazard corridor).
    OutSnapshot.PitExitLight = ResolvePitExitLightState(OutSnapshot);
}

EPitExitLightState ResolvePitExitLightState(const FLiveCircuitSignalSnapshot& Snapshot)
{
    if (!Snapshot.bValid || Snapshot.bInMenuShowcase || Snapshot.bStartHoldActive)
    {
        return EPitExitLightState::Off;
    }
    if (Snapshot.GlobalFlag == EFiaFlagState::Checkered)
    {
        return EPitExitLightState::Red;
    }
    const int32 Count = FMath::Clamp(int32(Snapshot.ActiveHazardCount), 0, MaxActiveHazards);
    for (int32 I = 0; I < Count; ++I)
    {
        const FTrackHazardZone& H = Snapshot.Hazards[I];
        if (H.Severity != EFiaFlagState::Yellow && H.Severity != EFiaFlagState::DoubleYellow)
        {
            continue;
        }
        const float DeltaFromSfM = WrapSignedDeltaM(0.f, H.StationM, Snapshot.TrackLengthM);
        if (DeltaFromSfM >= -H.DownstreamClearM && DeltaFromSfM <= FConfig::PitExitHazardAheadM)
        {
            return EPitExitLightState::Red;
        }
    }
    return EPitExitLightState::Green;
}

EFiaFlagState ResolvePanelFlag(
    const FLiveCircuitSignalSnapshot& Snapshot,
    float PanelStationM,
    uint8 PanelSectorIndex,
    bool bStartStraightPanel)
{
    // Priority 1: Menu showcase or standing-start red-light hold -> Off.
    if (!Snapshot.bValid || Snapshot.bInMenuShowcase || Snapshot.bStartHoldActive)
    {
        return EFiaFlagState::Off;
    }

    // Priority 2: Race finish -> Checkered across all panels.
    if (Snapshot.GlobalFlag == EFiaFlagState::Checkered)
    {
        return EFiaFlagState::Checkered;
    }

    // Priority 3 & 4: DoubleYellow (within 350 m upstream / 35 m downstream) >
    // Yellow (within 350 m upstream / 35 m downstream, or upstream in same sector).
    // Panels > 35 m downstream of an incident immediately clear back to Green.
    const EFiaFlagState HazardFlag = EvaluateHazardFlagAtPoint(
        Snapshot, PanelStationM, PanelSectorIndex, INDEX_NONE, nullptr);
    if (HazardFlag == EFiaFlagState::DoubleYellow || HazardFlag == EFiaFlagState::Yellow)
    {
        return HazardFlag;
    }

    // Priority 5: Blue flag on panels up to 250 m ahead of focus car when focus car has Blue flag.
    if (Snapshot.bFocusCarBlueFlag)
    {
        const float DeltaAheadOfFocus = WrapSignedDeltaM(
            Snapshot.FocusCarStationM, PanelStationM, Snapshot.TrackLengthM);
        if (DeltaAheadOfFocus >= 0.f && DeltaAheadOfFocus <= FConfig::BlueFlagPanelAheadM)
        {
            return EFiaFlagState::Blue;
        }
    }

    // Priority 6: Slippery surface (15 s dry->wet transition window or sustained Soaked track).
    if (Snapshot.SlipperyPanelRemainS > 0.f || Snapshot.bTrackSoaked)
    {
        return EFiaFlagState::SurfaceSlippery;
    }

    // Priority 7: White flag on start/finish straight panels during Final Lap.
    if (Snapshot.bFinalLapActive && bStartStraightPanel)
    {
        return EFiaFlagState::White;
    }

    // Priority 8: Normal clear racing -> Green.
    return EFiaFlagState::Green;
}
} // namespace TourCircuitSignals
