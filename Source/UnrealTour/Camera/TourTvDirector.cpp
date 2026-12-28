#include "TourTvDirector.h"
#include "TourTvCameraRigs.h"
#include "TourChaseCamera.h"

namespace TourTvDirectorInternal
{
    inline double WrapStationM(double StationM, double TrackLenM)
    {
        if (TrackLenM <= 1.0) return 0.0;
        double W = FMath::Fmod(StationM, TrackLenM);
        if (W < 0.0) W += TrackLenM;
        return W;
    }

    inline bool IsClassicTransition(ETourTvShotType From, ETourTvShotType To)
    {
        if (From == To) return false;
        switch (From)
        {
        case ETourTvShotType::FrontApproach:
            return To == ETourTvShotType::ApexPan
                || To == ETourTvShotType::RearReceding
                || To == ETourTvShotType::LowKerb;
        case ETourTvShotType::ApexPan:
            return To == ETourTvShotType::RearReceding
                || To == ETourTvShotType::ElevatedSweep
                || To == ETourTvShotType::FrontApproach;
        case ETourTvShotType::RearReceding:
            return To == ETourTvShotType::FrontApproach
                || To == ETourTvShotType::ElevatedSweep
                || To == ETourTvShotType::ApexPan;
        case ETourTvShotType::ElevatedSweep:
            return To == ETourTvShotType::FrontApproach
                || To == ETourTvShotType::ApexPan
                || To == ETourTvShotType::LowKerb;
        case ETourTvShotType::LowKerb:
            return To == ETourTvShotType::RearReceding
                || To == ETourTvShotType::FrontApproach
                || To == ETourTvShotType::ElevatedSweep;
        }
        return false;
    }

    inline bool IsRacecraftBattleState(TourRace::ERacecraftState State)
    {
        return State == TourRace::ERacecraftState::Overtaking
            || State == TourRace::ERacecraftState::Defending
            || State == TourRace::ERacecraftState::SideBySide
            || State == TourRace::ERacecraftState::Drafting;
    }

    inline double CircularDeltaMStatic(double FromM, double ToM, double TrackLenM)
    {
        if (TrackLenM <= 1.0) return ToM - FromM;
        double D = WrapStationM(ToM, TrackLenM) - WrapStationM(FromM, TrackLenM);
        if (D > 0.5 * TrackLenM) D -= TrackLenM;
        if (D < -0.5 * TrackLenM) D += TrackLenM;
        return D;
    }
}

double FTourTvDirector::FCritSpring::Advance(double Target, double OmegaRadS, double Dt)
{
    if (Dt <= 0.0 || !FMath::IsFinite(Dt) || !FMath::IsFinite(Target))
    {
        return Value;
    }
    // Exact analytical critically damped spring integration (unconditionally stable for any Dt).
    const double W = FMath::Max(0.1, OmegaRadS);
    const double E = FMath::Exp(-W * Dt);
    const double Err = Value - Target;
    const double C1 = Err;
    const double C2 = Velocity + W * Err;
    Value = Target + (C1 + C2 * Dt) * E;
    Velocity = (C2 - W * (C1 + C2 * Dt)) * E;
    if (!FMath::IsFinite(Value) || !FMath::IsFinite(Velocity))
    {
        Value = Target;
        Velocity = 0.0;
    }
    return Value;
}

void FTourTvDirector::ConfigureForCircuit(
    TourTrackRegistry::ETourCircuitId CircuitId,
    const TSharedPtr<const TourCircuit::FTourCircuitSurvey>& InSurvey)
{
    ActiveCircuitId = CircuitId;
    Survey = InSurvey;

    TArray<FTourTvCameraRig> Combined = TourTvCameraRigs::GetCuratedRigs(CircuitId);
    if (Survey.IsValid())
    {
        if (Combined.IsEmpty())
        {
            Combined = GenerateProceduralRigs(*Survey);
        }
        else
        {
            // Only append procedural H = 17.5 m PROC_BACKUP rigs when curated rigs do not already supply
            // >= 4 verified bIsBackupSafe cranes (prevents blind canopy injection on Monza's Parco di Monza!).
            int32 CuratedBackupCount = 0;
            for (const FTourTvCameraRig& R : Combined)
            {
                if (R.bIsBackupSafe)
                {
                    ++CuratedBackupCount;
                }
            }
            if (CuratedBackupCount < 4)
            {
                TArray<FTourTvCameraRig> Backups = GenerateBackupSafeRigs(*Survey);
                Combined.Append(MoveTemp(Backups));
            }
        }
    }
    BuildResolvedRigs(Combined);
    Reset();
}

void FTourTvDirector::ConfigureWithRigs(
    const TArray<FTourTvCameraRig>& InRigs,
    const TSharedPtr<const TourCircuit::FTourCircuitSurvey>& InSurvey)
{
    Survey = InSurvey;
    BuildResolvedRigs(InRigs);
    Reset();
}

void FTourTvDirector::Reset()
{
    ActiveRigIndex = INDEX_NONE;
    ClockS = 0.0;
    DwellS = 0.0;
    TimeSinceLastCutS = 100.0;
    OccludedAccumS = 0.0;
    DriftElapsedS = 0.0;
    LastScreenDirSign = 0.0;
    bPendingFocusCut = true;
    bHasAim = false;
    SmoothedAimDir = FVector::ForwardVector;
    ZoomFovSpring.Snap(42.0);
    BattleBlend = 0.0;
    ActiveBattleRivalIndex = INDEX_NONE;
    BattleRivalLockRemainingS = 0.0;
    bBattleLatched = false;
    bAutoBattleEnabled = false;
    FocusCarDwellS = 0.0;
    ManualOverrideCooldownRemainingS = 0.0;
    TrackedFocusCarIndex = INDEX_NONE;
    CurrentBattleHeatScore = 0.0;
    AutoBattleSecondaryCarIndex = INDEX_NONE;
    LastOutput = {};
    LastSnapshot = {};
    BlacklistUntilS.Init(-1.0, Rigs.Num());
}

void FTourTvDirector::OnFocusCarChanged()
{
    bPendingFocusCut = true;
    OccludedAccumS = 0.0;
}

void FTourTvDirector::SetAutoBattleEnabled(bool bEnabled)
{
    bAutoBattleEnabled = bEnabled;
    ManualOverrideCooldownRemainingS = 0.0;
    if (bAutoBattleEnabled)
    {
        FocusCarDwellS = 0.0;
    }
    LastSnapshot.bAutoBattleEnabled = bAutoBattleEnabled;
    LastSnapshot.bManualOverrideHold = false;
}

void FTourTvDirector::NotifyManualFocusOverride()
{
    OnFocusCarChanged();
    FocusCarDwellS = 0.0;
    if (bAutoBattleEnabled)
    {
        ManualOverrideCooldownRemainingS = FMath::Max(0.0, Tuning.ManualOverrideCooldownS);
    }
    LastSnapshot.bManualOverrideHold = IsManualOverrideHoldActive();
}

double FTourTvDirector::ComputeCarHealthFactor(
    const FTourTvCarSnapshot& Car,
    const FTuning& InTuning,
    bool bStandingStartHold)
{
    if (Car.bRetiredOrFinished)
    {
        return 0.05;
    }
    double Health = 1.0;
    if (Car.bRecovering)
    {
        Health *= 0.10;
    }
    if (!bStandingStartHold)
    {
        if (!FMath::IsFinite(Car.SpeedMps) || Car.SpeedMps <= InTuning.StalledSpeedMps)
        {
            Health *= 0.08;
        }
        else if (Car.SpeedMps < InTuning.HealthySpeedMps)
        {
            const double Denom = FMath::Max(1.0, InTuning.HealthySpeedMps - InTuning.StalledSpeedMps);
            const double Alpha = FMath::Clamp((Car.SpeedMps - InTuning.StalledSpeedMps) / Denom, 0.0, 1.0);
            Health *= FMath::Lerp(0.08, 1.0, Alpha);
        }
    }
    if (Car.bOffTrack)
    {
        Health *= 0.35;
    }
    return FMath::Clamp(Health, 0.0, 1.0);
}

double FTourTvDirector::ComputePositionStakesMultiplier(int32 RankA, int32 RankB)
{
    if (RankA <= 0 && RankB <= 0)
    {
        return 1.0;
    }
    const int32 MinRank = (RankA > 0 && RankB > 0) ? FMath::Min(RankA, RankB) : FMath::Max(RankA, RankB);
    const int32 MaxRank = (RankA > 0 && RankB > 0) ? FMath::Max(RankA, RankB) : MinRank;
    if (MinRank == 1 && MaxRank == 2) return 1.35; // P1 vs P2 lead battle
    if (MinRank == 1) return 1.25;                 // Leader defending P1 against P3+
    if (MinRank <= 3) return 1.18;                 // Podium battle
    if (MinRank <= 5) return 1.06;                 // Top-5 battle
    return 1.00;                                   // Midfield battle
}

bool FTourTvDirector::IsPairWheelToWheel(
    const FTourTvCarSnapshot& CarA,
    const FTourTvCarSnapshot& CarB,
    double TrackLenM)
{
    if (CarA.CarIndex == CarB.CarIndex) return false;
    const double LongGapM = FMath::Abs(TourTvDirectorInternal::CircularDeltaMStatic(CarA.StationM, CarB.StationM, TrackLenM));
    const double Dist3DM = FVector::Dist(CarA.WorldPosCm, CarB.WorldPosCm) * 0.01;
    if (!FMath::IsFinite(Dist3DM)) return false;
    const double LatGapM = FMath::Abs(CarA.LateralM - CarB.LateralM);
    const bool bGeoSideBySide = (LongGapM <= 7.0 && Dist3DM <= 11.0 && LatGapM >= 1.0 && LatGapM <= 7.0);
    const bool bRcWheelToWheel = (Dist3DM <= 13.0)
        && (CarA.RacecraftState == TourRace::ERacecraftState::SideBySide
            || CarB.RacecraftState == TourRace::ERacecraftState::SideBySide
            || CarA.RacecraftState == TourRace::ERacecraftState::Overtaking
            || CarB.RacecraftState == TourRace::ERacecraftState::Overtaking);
    return bGeoSideBySide || bRcWheelToWheel;
}

double FTourTvDirector::ComputePairBattleHeatScore(
    const FTourTvCarSnapshot& CarA,
    const FTourTvCarSnapshot& CarB,
    double TrackLenM,
    const FTuning& InTuning,
    const TourCircuit::FTourCircuitSurvey* InSurvey,
    bool bStandingStartHold)
{
    if (CarA.CarIndex == CarB.CarIndex) return 0.0;

    const double HealthA = ComputeCarHealthFactor(CarA, InTuning, bStandingStartHold);
    const double HealthB = ComputeCarHealthFactor(CarB, InTuning, bStandingStartHold);
    const double PairHealth = HealthA * HealthB;
    if (PairHealth <= 1.e-4) return 0.0;

    // SignedDeltaM > 0 means CarB is ahead of CarA along track direction.
    const double SignedDeltaM = TourTvDirectorInternal::CircularDeltaMStatic(CarA.StationM, CarB.StationM, TrackLenM);
    const double LongGapM = FMath::Abs(SignedDeltaM);
    const double Dist3DM = FVector::Dist(CarA.WorldPosCm, CarB.WorldPosCm) * 0.01;
    if (!FMath::IsFinite(Dist3DM)) return 0.0;

    double EffGapM = FMath::Min(LongGapM, Dist3DM);
    const double MeanSpeedMps = 0.5 * (FMath::Max(0.0, CarA.SpeedMps) + FMath::Max(0.0, CarB.SpeedMps));
    const double TimeGapS = LongGapM / FMath::Max(MeanSpeedMps, 15.0);

    // High-speed slipstream battle equivalence (Monza 315+ kph: 0.5 s tow = 45 m -> 19 m effective gap).
    if (MeanSpeedMps >= 60.0 && TimeGapS <= 0.75)
    {
        EffGapM = FMath::Min(EffGapM, TimeGapS * 38.0);
    }

    if (EffGapM >= InTuning.BattleZeroGapM && TimeGapS >= 1.35)
    {
        return 0.0;
    }

    // 1. Longitudinal gap score (peaks <= 15 m / < 0.8 s, smoothly decays past 35 m to 0 at 65 m).
    double GapScore = 0.0;
    if (EffGapM <= InTuning.BattlePeakGapM)
    {
        GapScore = 40.0 + 10.0 * (1.0 - EffGapM / FMath::Max(1.0, InTuning.BattlePeakGapM));
    }
    else if (EffGapM <= InTuning.BattleDecayStartM)
    {
        const double T = (EffGapM - InTuning.BattlePeakGapM)
            / FMath::Max(1.0, InTuning.BattleDecayStartM - InTuning.BattlePeakGapM);
        const double Smooth = 0.5 * (1.0 + FMath::Cos(UE_DOUBLE_PI * T));
        GapScore = 14.0 + 26.0 * Smooth;
    }
    else if (EffGapM < InTuning.BattleZeroGapM)
    {
        const double T = (EffGapM - InTuning.BattleDecayStartM)
            / FMath::Max(1.0, InTuning.BattleZeroGapM - InTuning.BattleDecayStartM);
        GapScore = 14.0 * FMath::Square(1.0 - T);
    }

    if (TimeGapS < InTuning.BattleTimeGapPeakS && MeanSpeedMps >= 12.0 && EffGapM < InTuning.BattleZeroGapM)
    {
        const double TimeFactor = FMath::Clamp(1.0 - TimeGapS / FMath::Max(0.1, InTuning.BattleTimeGapPeakS), 0.0, 1.0);
        GapScore += 8.0 * TimeFactor;
    }

    // 2. Closing velocity bonus (active overtake / slipstream / brake-zone lunge).
    const double LongClosingMps = (SignedDeltaM >= 0.0)
        ? (CarA.SpeedMps - CarB.SpeedMps)
        : (CarB.SpeedMps - CarA.SpeedMps);
    const FVector DirAB = (CarB.WorldPosCm - CarA.WorldPosCm).GetSafeNormal();
    const double Closing3DMps = FVector::DotProduct(CarA.WorldVelMps - CarB.WorldVelMps, DirAB);
    const double ClosingMps = FMath::Max(0.0, FMath::Max(LongClosingMps, Closing3DMps));
    const double ProxFactor = FMath::Clamp(1.0 - EffGapM / FMath::Max(1.0, InTuning.BattleDecayStartM), 0.0, 1.0);
    const double ClosingBonus = FMath::Clamp(ClosingMps / 8.0, 0.0, 1.0) * 18.0 * ProxFactor;

    // 3. Wheel-to-wheel / side-by-side & racecraft maneuver bonus.
    double ActionBonus = 0.0;
    const double LatGapM = FMath::Abs(CarA.LateralM - CarB.LateralM);
    const bool bGeoSideBySide = (LongGapM <= 7.0 && Dist3DM <= 11.0 && LatGapM >= 1.0 && LatGapM <= 7.0);
    if (bGeoSideBySide)
    {
        ActionBonus += 22.0;
    }
    if (EffGapM <= 30.0)
    {
        double StateBonus = 0.0;
        if (CarA.RacecraftState == TourRace::ERacecraftState::SideBySide
            || CarB.RacecraftState == TourRace::ERacecraftState::SideBySide)
        {
            StateBonus = FMath::Max(StateBonus, bGeoSideBySide ? 8.0 : 22.0);
        }
        if (CarA.RacecraftState == TourRace::ERacecraftState::Overtaking
            || CarB.RacecraftState == TourRace::ERacecraftState::Overtaking)
        {
            StateBonus = FMath::Max(StateBonus, 18.0);
        }
        if (CarA.RacecraftState == TourRace::ERacecraftState::Defending
            || CarB.RacecraftState == TourRace::ERacecraftState::Defending)
        {
            StateBonus = FMath::Max(StateBonus, 12.0);
        }
        if (CarA.RacecraftState == TourRace::ERacecraftState::Drafting
            || CarB.RacecraftState == TourRace::ERacecraftState::Drafting)
        {
            StateBonus = FMath::Max(StateBonus, 8.0);
        }
        ActionBonus += StateBonus;
    }

    // Brake-zone lunge bonus when approaching a tight overtaking corner (< 95 m radius) within speed-scaled braking distance ahead.
    if (InSurvey != nullptr && EffGapM <= 20.0 && ClosingMps >= 1.2)
    {
        const double BrakeLookaheadM = FMath::Clamp(MeanSpeedMps * 2.2, 130.0, 210.0);
        const double PairStationM = TourTvDirectorInternal::WrapStationM(
            CarA.StationM + 0.5 * SignedDeltaM, TrackLenM);
        for (const TourCircuit::FBendSpec& Bend : InSurvey->Bends)
        {
            if (Bend.MinRadiusM <= 1.0 || Bend.MinRadiusM > 95.0) continue;
            const double EntryM = Bend.EntryCm * 0.01;
            const double AheadM = TourTvDirectorInternal::CircularDeltaMStatic(PairStationM, EntryM, TrackLenM);
            if (AheadM >= -15.0 && AheadM <= BrakeLookaheadM)
            {
                ActionBonus += 8.0;
                break;
            }
        }
    }

    // 4. Position stakes multiplier & stalled/off-track health penalty.
    const double StakesMult = ComputePositionStakesMultiplier(CarA.Rank, CarB.Rank);
    return (GapScore + ClosingBonus + ActionBonus) * StakesMult * PairHealth;
}

bool FTourTvDirector::ShouldToggleAutoBattleOnInput(
    bool bMenuBlocking,
    bool bInspect,
    bool bTvBroadcastActive,
    bool bKeyBPressed,
    bool bGamepadTogglePressed)
{
    if (bMenuBlocking || bInspect || !bTvBroadcastActive)
    {
        return false;
    }
    return bKeyBPressed || bGamepadTogglePressed;
}

FString FTourTvDirector::FormatHudBadgeLabel(
    const FString& ZoneLabel,
    bool bAutoBattleEnabled,
    bool bManualOverrideHold)
{
    FString Result(TEXT("TV CAM"));
    if (!ZoneLabel.IsEmpty())
    {
        Result += TEXT(" \u00B7 ");
        Result += ZoneLabel;
    }
    if (bAutoBattleEnabled)
    {
        Result += bManualOverrideHold ? TEXT(" \u00B7 HOLD") : TEXT(" \u00B7 AUTO");
    }
    return Result;
}

FTourTvAutoBattleDecision FTourTvDirector::EvaluateAutoBattle(
    double Dt,
    int32 CurrentFocusCarIndex,
    TArrayView<const FTourTvCarSnapshot> AllCars,
    bool bStandingStartHold)
{
    const double SafeDt = (FMath::IsFinite(Dt) && Dt > 0.0) ? FMath::Min(Dt, 0.1) : 0.0;
    const double TrackLenM = (Survey.IsValid() && Survey->LengthCm > 100.0) ? (Survey->LengthCm * 0.01) : 5000.0;

    if (ManualOverrideCooldownRemainingS > 0.0)
    {
        ManualOverrideCooldownRemainingS = FMath::Max(0.0, ManualOverrideCooldownRemainingS - SafeDt);
    }

    if (TrackedFocusCarIndex != CurrentFocusCarIndex)
    {
        TrackedFocusCarIndex = CurrentFocusCarIndex;
        FocusCarDwellS = 0.0;
    }
    else
    {
        FocusCarDwellS += SafeDt;
    }

    const FTourTvCarSnapshot* FocusSnap = nullptr;
    for (const FTourTvCarSnapshot& Car : AllCars)
    {
        if (Car.CarIndex == CurrentFocusCarIndex)
        {
            FocusSnap = &Car;
            break;
        }
    }

    const double FocusHealth = FocusSnap
        ? ComputeCarHealthFactor(*FocusSnap, Tuning, bStandingStartHold)
        : 0.0;

    // Score current focus car's hottest active battle & nearest healthy rival gap.
    double CurrentFocusBestHeat = 0.0;
    int32 CurrentFocusBestRivalIdx = INDEX_NONE;
    double CurrentFocusNearestHealthyGapM = 1.e9;

    if (FocusSnap)
    {
        for (const FTourTvCarSnapshot& Other : AllCars)
        {
            if (Other.CarIndex == FocusSnap->CarIndex) continue;
            const double OtherHealth = ComputeCarHealthFactor(Other, Tuning, bStandingStartHold);
            if (OtherHealth > 0.5)
            {
                const double LongGapM = FMath::Abs(
                    TourTvDirectorInternal::CircularDeltaMStatic(FocusSnap->StationM, Other.StationM, TrackLenM));
                const double Dist3DM = FVector::Dist(FocusSnap->WorldPosCm, Other.WorldPosCm) * 0.01;
                if (FMath::IsFinite(Dist3DM))
                {
                    CurrentFocusNearestHealthyGapM = FMath::Min(CurrentFocusNearestHealthyGapM, FMath::Min(LongGapM, Dist3DM));
                }
            }
            const double PairHeat = ComputePairBattleHeatScore(
                *FocusSnap, Other, TrackLenM, Tuning, Survey.Get(), bStandingStartHold);
            if (PairHeat > CurrentFocusBestHeat)
            {
                CurrentFocusBestHeat = PairHeat;
                CurrentFocusBestRivalIdx = Other.CarIndex;
            }
        }
    }

    // Score every active car pair on track to find the hottest global battle.
    double BestPairHeat = 0.0;
    const FTourTvCarSnapshot* BestPairA = nullptr;
    const FTourTvCarSnapshot* BestPairB = nullptr;
    bool bBestPairWheelToWheel = false;

    for (int32 I = 0; I < AllCars.Num(); ++I)
    {
        for (int32 J = I + 1; J < AllCars.Num(); ++J)
        {
            const double Heat = ComputePairBattleHeatScore(
                AllCars[I], AllCars[J], TrackLenM, Tuning, Survey.Get(), bStandingStartHold);
            if (Heat > BestPairHeat)
            {
                BestPairHeat = Heat;
                BestPairA = &AllCars[I];
                BestPairB = &AllCars[J];
                bBestPairWheelToWheel = IsPairWheelToWheel(AllCars[I], AllCars[J], TrackLenM);
            }
        }
    }

    // Track healthiest leader fallback in case the current focus car stalls/retires with no battles on track.
    int32 BestSoloCarIdx = CurrentFocusCarIndex;
    double BestSoloScore = -1.0;
    for (const FTourTvCarSnapshot& Car : AllCars)
    {
        const double H = ComputeCarHealthFactor(Car, Tuning, bStandingStartHold);
        if (H <= 0.5) continue;
        const double RankScore = (Car.Rank > 0) ? FMath::Max(1.0, 12.0 - double(Car.Rank)) : 2.0;
        const double SoloScore = H * RankScore;
        if (SoloScore > BestSoloScore)
        {
            BestSoloScore = SoloScore;
            BestSoloCarIdx = Car.CarIndex;
        }
    }

    CurrentBattleHeatScore = CurrentFocusBestHeat;
    AutoBattleSecondaryCarIndex = CurrentFocusBestRivalIdx;

    FTourTvAutoBattleDecision Dec;
    Dec.bAutoBattleEnabled = bAutoBattleEnabled;
    Dec.bManualOverrideHold = IsManualOverrideHoldActive();
    Dec.bShouldSwitchFocusCar = false;
    Dec.RecommendedFocusCarIndex = CurrentFocusCarIndex;
    Dec.SecondaryCarIndex = CurrentFocusBestRivalIdx;
    Dec.CurrentBattleHeatScore = CurrentFocusBestHeat;
    Dec.BestBattleHeatScore = BestPairHeat;
    Dec.FocusDwellSeconds = FocusCarDwellS;
    Dec.ManualOverrideRemainingS = ManualOverrideCooldownRemainingS;

    if (!bAutoBattleEnabled || Dec.bManualOverrideHold || bStandingStartHold || AllCars.Num() < 2)
    {
        LastSnapshot.bAutoBattleEnabled = bAutoBattleEnabled;
        LastSnapshot.bManualOverrideHold = Dec.bManualOverrideHold;
        LastSnapshot.BattleHeatScore = float(CurrentBattleHeatScore);
        return Dec;
    }

    // Pick which car in the winning pair to focus (never ping-pong inside the pair if focus is already one of them!).
    auto PickPrimaryCarInPair = [&](const FTourTvCarSnapshot& A, const FTourTvCarSnapshot& B, int32& OutSecondary) -> int32
    {
        if (A.CarIndex == CurrentFocusCarIndex) { OutSecondary = B.CarIndex; return A.CarIndex; }
        if (B.CarIndex == CurrentFocusCarIndex) { OutSecondary = A.CarIndex; return B.CarIndex; }

        // Prefer actively overtaking/trailing attacker; tie-break by better race standing (lower Rank).
        const double SignedDeltaM = TourTvDirectorInternal::CircularDeltaMStatic(A.StationM, B.StationM, TrackLenM);
        const bool bAIsTrailing = (SignedDeltaM > 0.5);
        const bool bBIsTrailing = (SignedDeltaM < -0.5);
        const bool bAClosing = bAIsTrailing && (A.SpeedMps > B.SpeedMps + 0.5 || A.RacecraftState == TourRace::ERacecraftState::Overtaking);
        const bool bBClosing = bBIsTrailing && (B.SpeedMps > A.SpeedMps + 0.5 || B.RacecraftState == TourRace::ERacecraftState::Overtaking);

        if (bAClosing && !bBClosing) { OutSecondary = B.CarIndex; return A.CarIndex; }
        if (bBClosing && !bAClosing) { OutSecondary = A.CarIndex; return B.CarIndex; }
        if (A.Rank > 0 && B.Rank > 0 && A.Rank != B.Rank)
        {
            if (A.Rank < B.Rank) { OutSecondary = B.CarIndex; return A.CarIndex; }
            OutSecondary = A.CarIndex;
            return B.CarIndex;
        }
        OutSecondary = B.CarIndex;
        return A.CarIndex;
    };

    const bool bFocusInBestPair = BestPairA && BestPairB
        && (BestPairA->CarIndex == CurrentFocusCarIndex || BestPairB->CarIndex == CurrentFocusCarIndex);

    if (BestPairA && BestPairB && !bFocusInBestPair)
    {
        const double RequiredHeat = FMath::Max(
            Tuning.AutoBattleMinSwitchHeat,
            FMath::Max(
                CurrentFocusBestHeat * (1.0 + Tuning.AutoBattleChallengerMargin),
                CurrentFocusBestHeat + Tuning.AutoBattleMinAbsoluteMargin));

        const bool bNormalSwitch = (FocusCarDwellS >= Tuning.AutoBattleMinDwellS)
            && (BestPairHeat >= RequiredHeat);
        const bool bBreakApartEarlySwitch = (FocusCarDwellS >= Tuning.AutoBattleEarlyBreakMinDwellS)
            && (CurrentFocusNearestHealthyGapM > Tuning.AutoBattleBreakApartGapM)
            && bBestPairWheelToWheel
            && (BestPairHeat >= Tuning.AutoBattleWheelToWheelMinHeat)
            && (BestPairHeat >= RequiredHeat);
        const bool bStalledCarSwitch = (FocusHealth <= 0.15)
            && (FocusCarDwellS >= Tuning.AutoBattleEarlyBreakMinDwellS)
            && (BestPairHeat >= Tuning.AutoBattleMinSwitchHeat);

        if (bNormalSwitch || bBreakApartEarlySwitch || bStalledCarSwitch)
        {
            int32 ChosenSecondary = INDEX_NONE;
            const int32 ChosenPrimary = PickPrimaryCarInPair(*BestPairA, *BestPairB, ChosenSecondary);
            if (ChosenPrimary != CurrentFocusCarIndex)
            {
                Dec.bShouldSwitchFocusCar = true;
                Dec.RecommendedFocusCarIndex = ChosenPrimary;
                Dec.SecondaryCarIndex = ChosenSecondary;
                Dec.CurrentBattleHeatScore = BestPairHeat;
                TrackedFocusCarIndex = ChosenPrimary;
                FocusCarDwellS = 0.0;
                CurrentBattleHeatScore = BestPairHeat;
                AutoBattleSecondaryCarIndex = ChosenSecondary;
                return Dec;
            }
        }
    }

    // If current focus car is stalled/retired/broken and no battle is hot enough, fall back cleanly to healthy leader.
    if (FocusHealth <= 0.15
        && FocusCarDwellS >= Tuning.AutoBattleEarlyBreakMinDwellS
        && BestSoloCarIdx != CurrentFocusCarIndex
        && BestSoloScore > 0.0)
    {
        Dec.bShouldSwitchFocusCar = true;
        Dec.RecommendedFocusCarIndex = BestSoloCarIdx;
        Dec.SecondaryCarIndex = INDEX_NONE;
        Dec.CurrentBattleHeatScore = 0.0;
        TrackedFocusCarIndex = BestSoloCarIdx;
        FocusCarDwellS = 0.0;
        CurrentBattleHeatScore = 0.0;
        AutoBattleSecondaryCarIndex = INDEX_NONE;
        return Dec;
    }

    LastSnapshot.bAutoBattleEnabled = bAutoBattleEnabled;
    LastSnapshot.bManualOverrideHold = Dec.bManualOverrideHold;
    LastSnapshot.BattleHeatScore = float(CurrentBattleHeatScore);
    return Dec;
}

void FTourTvDirector::SyncSnapshot(
    const FTourTvDirectorInput& In,
    const FTourTvDirectorOutput& Out,
    const TCHAR* ZoneLiteral)
{
    const double TrackLenM = (Survey.IsValid() && Survey->LengthCm > 100.0) ? (Survey->LengthCm * 0.01) : 5000.0;

    // Keep BattleHeatScore & SecondaryCarIndex freshly synced even when Update() is called standalone.
    double LiveHeat = 0.0;
    int32 BestHeatRivalIdx = INDEX_NONE;
    for (const FTourTvCarSnapshot& R : In.Rivals)
    {
        if (R.CarIndex == In.Focus.CarIndex) continue;
        const double H = ComputePairBattleHeatScore(
            In.Focus, R, TrackLenM, Tuning, Survey.Get(), In.bStandingStartHold);
        if (H > LiveHeat)
        {
            LiveHeat = H;
            BestHeatRivalIdx = R.CarIndex;
        }
    }
    CurrentBattleHeatScore = LiveHeat;
    AutoBattleSecondaryCarIndex = BestHeatRivalIdx;

    LastSnapshot.ActiveRigId = Out.ActiveRigId;
    FMemory::Memzero(LastSnapshot.ZoneCode, sizeof(LastSnapshot.ZoneCode));
    if (ZoneLiteral && *ZoneLiteral)
    {
        FCString::Strncpy(LastSnapshot.ZoneCode, ZoneLiteral, UE_ARRAY_COUNT(LastSnapshot.ZoneCode));
    }
    LastSnapshot.CameraLocationCm = Out.CamWorldPosCm;
    LastSnapshot.CameraRotationDeg = Out.CamWorldRot;
    LastSnapshot.FovDeg = Out.HorizontalFovDeg;
    LastSnapshot.FocusCarIndex = In.Focus.CarIndex;
    LastSnapshot.SecondaryCarIndex = (Out.BattleRivalCarIndex != INDEX_NONE)
        ? Out.BattleRivalCarIndex
        : BestHeatRivalIdx;
    LastSnapshot.BattleHeatScore = float(LiveHeat);
    LastSnapshot.bHardCutThisFrame = Out.bCameraCutThisFrame;
    LastSnapshot.bAutoBattleEnabled = bAutoBattleEnabled;
    LastSnapshot.bManualOverrideHold = IsManualOverrideHoldActive();
    LastSnapshot.TimestampSec = ClockS;
}

bool FTourTvDirector::IsRigBlacklisted(int32 RigIndex) const
{
    return BlacklistUntilS.IsValidIndex(RigIndex) && ClockS < BlacklistUntilS[RigIndex];
}

double FTourTvDirector::GetRigBlacklistRemainingS(int32 RigIndex) const
{
    if (!BlacklistUntilS.IsValidIndex(RigIndex)) return 0.0;
    return FMath::Max(0.0, BlacklistUntilS[RigIndex] - ClockS);
}

void FTourTvDirector::BuildResolvedRigs(const TArray<FTourTvCameraRig>& InSpecs)
{
    RigSpecs = InSpecs;
    Rigs.Reset();
    Rigs.Reserve(InSpecs.Num());
    BlacklistUntilS.Init(-1.0, InSpecs.Num());

    const bool bHasSurvey = Survey.IsValid() && Survey->LengthCm > 100.0;
    const double TrackLenM = bHasSurvey ? (Survey->LengthCm * 0.01) : 5000.0;

    for (const FTourTvCameraRig& Spec : InSpecs)
    {
        FResolvedRig Resolved;
        Resolved.Spec = Spec;
        Resolved.TrackSideSign = (Spec.LateralOffsetM >= 0.0) ? 1.0 : -1.0;

        if (Spec.bUseWorldAnchor)
        {
            Resolved.BaseAnchorWorldCm = Spec.WorldAnchorCm;
            Resolved.RoadZCm = Spec.WorldAnchorCm.Z - Spec.HeightAboveRoadM * 100.0;
            Resolved.DriftWorldVelMps = Spec.DriftVelMps;
        }
        else if (bHasSurvey)
        {
            const double AnchorCm = TourTvDirectorInternal::WrapStationM(Spec.AnchorStationM, TrackLenM) * 100.0;
            const int32 Idx = Survey->SampleIndex(AnchorCm);
            const FVector RoadCenter = Survey->At(Idx);
            const FVector Along2D = Survey->Along2D(Idx);
            const FVector Right2D = (FVector::UpVector ^ Along2D).GetSafeNormal();

            const double LatCm = Spec.LateralOffsetM * 100.0;
            const double Camber = Survey->CamberAt(Idx);
            const double RoadEdgeZCm = RoadCenter.Z - LatCm * FMath::Tan(Camber) * 0.35;
            Resolved.RoadZCm = RoadCenter.Z;

            FVector AnchorPos = RoadCenter + Right2D * LatCm;
            AnchorPos.Z = RoadEdgeZCm + Spec.HeightAboveRoadM * 100.0;

            // Detect Suzuka Figure-8 underpass portal rigs and non-drivable overhead bridge portal rigs (e.g. Monza Sopraelevata).
            bool bInUnderpassCorridor = false;
            const double WrappedAnchorM = TourTvDirectorInternal::WrapStationM(Spec.AnchorStationM, TrackLenM);
            if (Survey->Crossover.bActive)
            {
                const double UStart = Survey->Crossover.UnderpassStartM - 45.0;
                const double UEnd = Survey->Crossover.UnderpassEndM + 45.0;
                bInUnderpassCorridor = (WrappedAnchorM >= UStart && WrappedAnchorM <= UEnd)
                    && (Spec.HeightAboveRoadM <= 4.0);
                Resolved.bIsUnderpassRig = bInUnderpassCorridor;

                // If anchor XY sits inside crossover AABB and rig serves underpass, clamp strictly below soffit.
                if (bInUnderpassCorridor && Survey->Crossover.AabbCm.bIsValid
                    && Survey->Crossover.AabbCm.IsInsideOrOn(FVector2D(AnchorPos.X, AnchorPos.Y)))
                {
                    const double MaxZ = Survey->Crossover.OverpassSoffitZCm - Tuning.OverpassSoffitMarginCm;
                    AnchorPos.Z = FMath::Min(AnchorPos.Z, MaxZ);
                }
            }
            for (const TourCircuit::FOverheadStructureZone& Zone : Survey->OverheadStructures)
            {
                const double ZoneMidM = 0.5 * (Zone.StartM + Zone.EndM);
                const double HalfSpanM = 0.5 * FMath::Abs(Zone.EndM - Zone.StartM) + 45.0;
                const bool bNearZone = FMath::Abs(TourTvDirectorInternal::CircularDeltaMStatic(WrappedAnchorM, ZoneMidM, TrackLenM)) <= HalfSpanM;
                if (bNearZone && Spec.HeightAboveRoadM <= 4.0)
                {
                    bInUnderpassCorridor = true;
                    Resolved.bIsUnderpassRig = true;
                    if (Zone.AabbCm.IsValid
                        && AnchorPos.X >= Zone.AabbCm.Min.X && AnchorPos.X <= Zone.AabbCm.Max.X
                        && AnchorPos.Y >= Zone.AabbCm.Min.Y && AnchorPos.Y <= Zone.AabbCm.Max.Y)
                    {
                        const double MaxZ = Zone.SoffitZCm - Tuning.OverpassSoffitMarginCm;
                        AnchorPos.Z = FMath::Min(AnchorPos.Z, MaxZ);
                    }
                }
            }

            // Ensure non-underpass rigs never spawn inside a sloped hillside on 3D circuits (Spa/Suzuka/Monza).
            if (!bInUnderpassCorridor && Survey->ElevationFallback.IsValid())
            {
                double TerrainM = 0.0;
                if (Survey->ElevationFallback.SampleHeightM(AnchorPos.X, AnchorPos.Y, TerrainM))
                {
                    bool bInsideOverheadAabb = Survey->Crossover.bActive
                        && Survey->Crossover.AabbCm.bIsValid
                        && Survey->Crossover.AabbCm.IsInsideOrOn(FVector2D(AnchorPos.X, AnchorPos.Y));
                    if (!bInsideOverheadAabb)
                    {
                        for (const TourCircuit::FOverheadStructureZone& Zone : Survey->OverheadStructures)
                        {
                            if (Zone.AabbCm.IsValid
                                && AnchorPos.X >= Zone.AabbCm.Min.X && AnchorPos.X <= Zone.AabbCm.Max.X
                                && AnchorPos.Y >= Zone.AabbCm.Min.Y && AnchorPos.Y <= Zone.AabbCm.Max.Y)
                            {
                                bInsideOverheadAabb = true;
                                break;
                            }
                        }
                    }
                    if (!bInsideOverheadAabb)
                    {
                        const double MinGroundClearCm = (Spec.ShotType == ETourTvShotType::LowKerb) ? 140.0 : 250.0;
                        AnchorPos.Z = FMath::Max(AnchorPos.Z, TerrainM * 100.0 + MinGroundClearCm);
                    }
                }
            }

            Resolved.BaseAnchorWorldCm = AnchorPos;
            // Convert spline-local DriftVelMps (X = along track, Y = right, Z = up) to world velocity.
            Resolved.DriftWorldVelMps = Along2D * Spec.DriftVelMps.X
                + Right2D * Spec.DriftVelMps.Y
                + FVector::UpVector * Spec.DriftVelMps.Z;
        }
        else
        {
            Resolved.BaseAnchorWorldCm = FVector(Spec.AnchorStationM * 100.0, Spec.LateralOffsetM * 100.0, Spec.HeightAboveRoadM * 100.0);
            Resolved.DriftWorldVelMps = Spec.DriftVelMps;
        }

        Rigs.Add(MoveTemp(Resolved));
    }
}

FVector FTourTvDirector::EvaluateRigPositionCm(int32 RigIdx, double ElapsedDriftS, double FocusStationM, FVector& OutVelMps) const
{
    OutVelMps = FVector::ZeroVector;
    if (!Rigs.IsValidIndex(RigIdx)) return FVector::ZeroVector;

    const FResolvedRig& Rig = Rigs[RigIdx];
    FVector PosCm = Rig.BaseAnchorWorldCm;

    const double DriftSpeedMps = Rig.DriftWorldVelMps.Size();
    if (DriftSpeedMps > 1.e-4 && Rig.Spec.MaxDriftDistM > 1.e-3 && ElapsedDriftS > 0.0)
    {
        const double TravelM = DriftSpeedMps * ElapsedDriftS;
        if (TravelM < Rig.Spec.MaxDriftDistM)
        {
            PosCm += Rig.DriftWorldVelMps * (ElapsedDriftS * 100.0);
            OutVelMps = Rig.DriftWorldVelMps;
        }
        else
        {
            const FVector DriftDir = Rig.DriftWorldVelMps / DriftSpeedMps;
            PosCm += DriftDir * (Rig.Spec.MaxDriftDistM * 100.0);
            OutVelMps = FVector::ZeroVector;
        }
    }

    if (Survey.IsValid())
    {
        if (Survey->Crossover.bActive)
        {
            ClampCameraUnderBridgeSoffit(Survey->Crossover, FocusStationM, PosCm, Tuning.OverpassSoffitMarginCm);
        }
        const double TrackLenM = Survey->LengthCm * 0.01;
        for (const TourCircuit::FOverheadStructureZone& Zone : Survey->OverheadStructures)
        {
            ClampCameraUnderOverheadSoffit(Zone, FocusStationM, PosCm, Tuning.OverpassSoffitMarginCm, TrackLenM);
        }
    }
    return PosCm;
}

bool FTourTvDirector::IsStationInInterval(double StationM, double StartM, double EndM, double TrackLenM) const
{
    if (TrackLenM <= 1.0) return false;
    const double S = TourTvDirectorInternal::WrapStationM(StationM, TrackLenM);
    const double A = TourTvDirectorInternal::WrapStationM(StartM, TrackLenM);
    const double B = TourTvDirectorInternal::WrapStationM(EndM, TrackLenM);
    if (A <= B)
    {
        return S >= A && S <= B;
    }
    // Wrap-around across Start/Finish line (e.g., 5720 -> 260 on Silverstone).
    return S >= A || S <= B;
}

double FTourTvDirector::CircularDeltaM(double FromM, double ToM, double TrackLenM) const
{
    if (TrackLenM <= 1.0) return ToM - FromM;
    double D = TourTvDirectorInternal::WrapStationM(ToM, TrackLenM) - TourTvDirectorInternal::WrapStationM(FromM, TrackLenM);
    if (D > 0.5 * TrackLenM) D -= TrackLenM;
    if (D < -0.5 * TrackLenM) D += TrackLenM;
    return D;
}

double FTourTvDirector::DistanceToExitM(double StationM, double EnterM, double ExitM, double TrackLenM) const
{
    if (!IsStationInInterval(StationM, EnterM, ExitM, TrackLenM))
    {
        return -1.0;
    }
    const double S = TourTvDirectorInternal::WrapStationM(StationM, TrackLenM);
    const double B = TourTvDirectorInternal::WrapStationM(ExitM, TrackLenM);
    double Rem = B - S;
    if (Rem < 0.0) Rem += TrackLenM;
    return Rem;
}

bool FTourTvDirector::DoesSegmentIntersectCrossoverBridge(
    const TourCircuit::FCrossoverZone& Crossover,
    const FVector& SegmentACm,
    const FVector& SegmentBCm)
{
    if (!Crossover.bActive || !Crossover.AabbCm.bIsValid)
    {
        return false;
    }
    // Bridge deck slab occupies Crossover.AabbCm in XY and [OverpassSoffitZCm - 25, OverpassSoffitZCm + 240] in Z
    // (covers soffit beam, 100 cm deck thickness, and solid bridge parapets/barriers).
    const FVector BoxMin(Crossover.AabbCm.Min.X, Crossover.AabbCm.Min.Y, Crossover.OverpassSoffitZCm - 25.0);
    const FVector BoxMax(Crossover.AabbCm.Max.X, Crossover.AabbCm.Max.Y, Crossover.OverpassSoffitZCm + 240.0);

    const FVector D = SegmentBCm - SegmentACm;
    double TMin = 0.0;
    double TMax = 1.0;

    auto ClipAxis = [&](double Origin, double Dir, double MinB, double MaxB) -> bool
    {
        if (FMath::Abs(Dir) < 1.e-6)
        {
            return (Origin >= MinB && Origin <= MaxB);
        }
        double T1 = (MinB - Origin) / Dir;
        double T2 = (MaxB - Origin) / Dir;
        if (T1 > T2) Swap(T1, T2);
        TMin = FMath::Max(TMin, T1);
        TMax = FMath::Min(TMax, T2);
        return TMin <= TMax;
    };

    if (!ClipAxis(SegmentACm.X, D.X, BoxMin.X, BoxMax.X)) return false;
    if (!ClipAxis(SegmentACm.Y, D.Y, BoxMin.Y, BoxMax.Y)) return false;
    if (!ClipAxis(SegmentACm.Z, D.Z, BoxMin.Z, BoxMax.Z)) return false;
    return TMax >= 0.0 && TMin <= 1.0;
}

bool FTourTvDirector::DoesSegmentIntersectOverheadStructure(
    const TourCircuit::FOverheadStructureZone& Zone,
    const FVector& SegmentACm,
    const FVector& SegmentBCm)
{
    if (!Zone.AabbCm.IsValid)
    {
        return false;
    }
    // Solid overhead deck slab starts at SoffitZCm - 25 cm (leaving underpass airspace below soffit clear)
    // and extends through deck thickness + bridge parapet walls.
    const double SlabMinZ = Zone.SoffitZCm - 25.0;
    const double SlabMaxZ = FMath::Max(
        Zone.AabbCm.Max.Z,
        Zone.SoffitZCm + FMath::Max(Zone.DeckThicknessCm, 90.0) + 150.0);
    const FVector BoxMin(Zone.AabbCm.Min.X, Zone.AabbCm.Min.Y, SlabMinZ);
    const FVector BoxMax(Zone.AabbCm.Max.X, Zone.AabbCm.Max.Y, SlabMaxZ);

    const FVector D = SegmentBCm - SegmentACm;
    double TMin = 0.0;
    double TMax = 1.0;

    auto ClipAxis = [&](double Origin, double Dir, double MinB, double MaxB) -> bool
    {
        if (FMath::Abs(Dir) < 1.e-6)
        {
            return (Origin >= MinB && Origin <= MaxB);
        }
        double T1 = (MinB - Origin) / Dir;
        double T2 = (MaxB - Origin) / Dir;
        if (T1 > T2) Swap(T1, T2);
        TMin = FMath::Max(TMin, T1);
        TMax = FMath::Min(TMax, T2);
        return TMin <= TMax;
    };

    if (!ClipAxis(SegmentACm.X, D.X, BoxMin.X, BoxMax.X)) return false;
    if (!ClipAxis(SegmentACm.Y, D.Y, BoxMin.Y, BoxMax.Y)) return false;
    if (!ClipAxis(SegmentACm.Z, D.Z, BoxMin.Z, BoxMax.Z)) return false;
    return TMax >= 0.0 && TMin <= 1.0;
}

bool FTourTvDirector::ClampCameraUnderBridgeSoffit(
    const TourCircuit::FCrossoverZone& Crossover,
    double FocusStationM,
    FVector& InOutCamPosCm,
    double MarginCm)
{
    if (!Crossover.bActive || !Crossover.AabbCm.bIsValid)
    {
        return false;
    }
    const double StartM = Crossover.UnderpassStartM - FTourChaseCamera::UnderpassApproachMarginM;
    const double EndM = Crossover.UnderpassEndM + FTourChaseCamera::UnderpassApproachMarginM;
    if (FocusStationM < StartM || FocusStationM > EndM)
    {
        return false;
    }
    if (!Crossover.AabbCm.IsInsideOrOn(FVector2D(InOutCamPosCm.X, InOutCamPosCm.Y)))
    {
        return false;
    }
    const double MaxCamZCm = Crossover.OverpassSoffitZCm - MarginCm;
    if (InOutCamPosCm.Z > MaxCamZCm)
    {
        InOutCamPosCm.Z = MaxCamZCm;
        return true;
    }
    return false;
}

bool FTourTvDirector::ClampCameraUnderOverheadSoffit(
    const TourCircuit::FOverheadStructureZone& Zone,
    double FocusStationM,
    FVector& InOutCamPosCm,
    double MarginCm,
    double TrackLenM)
{
    if (!Zone.AabbCm.IsValid)
    {
        return false;
    }
    bool bNearCorridor = false;
    if (TrackLenM > 1.0)
    {
        const double MidM = 0.5 * (Zone.StartM + Zone.EndM);
        const double HalfSpanM = 0.5 * FMath::Abs(Zone.EndM - Zone.StartM) + FTourChaseCamera::UnderpassApproachMarginM;
        const double DeltaM = TourTvDirectorInternal::CircularDeltaMStatic(FocusStationM, MidM, TrackLenM);
        bNearCorridor = (FMath::Abs(DeltaM) <= HalfSpanM);
    }
    else
    {
        const double StartM = Zone.StartM - FTourChaseCamera::UnderpassApproachMarginM;
        const double EndM = Zone.EndM + FTourChaseCamera::UnderpassApproachMarginM;
        bNearCorridor = (FocusStationM >= StartM && FocusStationM <= EndM);
    }
    if (!bNearCorridor)
    {
        return false;
    }
    if (InOutCamPosCm.X < Zone.AabbCm.Min.X || InOutCamPosCm.X > Zone.AabbCm.Max.X ||
        InOutCamPosCm.Y < Zone.AabbCm.Min.Y || InOutCamPosCm.Y > Zone.AabbCm.Max.Y)
    {
        return false;
    }
    const double MaxCamZCm = Zone.SoffitZCm - MarginCm;
    if (InOutCamPosCm.Z > MaxCamZCm)
    {
        InOutCamPosCm.Z = MaxCamZCm;
        return true;
    }
    return false;
}

double FTourTvDirector::CompressBroadcastAudioDistanceM(double RawDistM)
{
    if (!FMath::IsFinite(RawDistM) || RawDistM <= 0.0)
    {
        return 0.0;
    }
    constexpr double PivotM = 16.0;
    constexpr double SpanM = 36.0;
    constexpr double ScaleM = 75.0;
    if (RawDistM <= PivotM)
    {
        return RawDistM;
    }
    const double Compressed = PivotM + SpanM * FMath::Tanh((RawDistM - PivotM) / ScaleM);
    return FMath::Min(RawDistM, Compressed);
}

bool FTourTvDirector::ProjectWorldPointToViewportUV(
    const FVector& CamPosCm,
    const FRotator& CamRot,
    float HorizontalFovDeg,
    const FVector& WorldPointCm,
    FVector2D& OutUV,
    double AspectRatio)
{
    const FRotationMatrix Mat(CamRot);
    const FVector Fwd = Mat.GetScaledAxis(EAxis::X);
    const FVector Right = Mat.GetScaledAxis(EAxis::Y);
    const FVector Up = Mat.GetScaledAxis(EAxis::Z);
    const FVector Delta = WorldPointCm - CamPosCm;

    const double Z = FVector::DotProduct(Delta, Fwd);
    if (Z <= 1.0)
    {
        OutUV = FVector2D(-1.0, -1.0);
        return false;
    }
    const double X = FVector::DotProduct(Delta, Right);
    const double Y = FVector::DotProduct(Delta, Up);

    const double SafeAspect = FMath::Max(0.5, AspectRatio);
    const double TanHalfH = FMath::Tan(FMath::DegreesToRadians(FMath::Clamp(double(HorizontalFovDeg), 10.0, 170.0) * 0.5));
    const double TanHalfV = TanHalfH / SafeAspect;

    OutUV.X = 0.5 + 0.5 * (X / (Z * FMath::Max(1.e-6, TanHalfH)));
    OutUV.Y = 0.5 - 0.5 * (Y / (Z * FMath::Max(1.e-6, TanHalfV)));
    return true;
}

bool FTourTvDirector::IsAnalyticalLosBlocked(
    int32 RigIdx,
    const FVector& CamPosCm,
    const FTourTvCarSnapshot& Focus,
    double LookaheadS) const
{
    if (!Survey.IsValid() || !Rigs.IsValidIndex(RigIdx)) return false;

    const FResolvedRig& Rig = Rigs[RigIdx];
    const double TrackLenM = Survey->LengthCm * 0.01;

    // Predict car position LookaheadS ahead so bridge / crest cuts fire BEFORE occlusion.
    // For high-speed 315+ kph approaches (e.g. Monza Serraglio -> Sopraelevata), scale bridge lead to Max(0.30 s, 60 m / SpeedMps).
    const double BridgeLookaheadS = (LookaheadS > 0.0 && Focus.SpeedMps > 1.0)
        ? FMath::Max(LookaheadS, Tuning.BridgeEarlyCutMinDistM / FMath::Max(Focus.SpeedMps, 20.0))
        : LookaheadS;
    const double ExcludeLookaheadS = (Focus.SpeedMps > 65.0) ? BridgeLookaheadS : LookaheadS;

    const FVector CurrentRoofCm = Focus.WorldPosCm + FVector(0.0, 0.0, 115.0);
    const FVector TargetRoofCm = Focus.WorldPosCm + Focus.WorldVelMps * (LookaheadS * 100.0) + FVector(0.0, 0.0, 115.0);
    const FVector BridgeTargetRoofCm = Focus.WorldPosCm + Focus.WorldVelMps * (BridgeLookaheadS * 100.0) + FVector(0.0, 0.0, 115.0);
    const double PredictedStationM = TourTvDirectorInternal::WrapStationM(Focus.StationM + Focus.SpeedMps * ExcludeLookaheadS, TrackLenM);
    const double BridgePredictedStationM = TourTvDirectorInternal::WrapStationM(Focus.StationM + Focus.SpeedMps * BridgeLookaheadS, TrackLenM);

    // 1. Explicit rig exclusion range (e.g., Suzuka Degner 2 & Crossover/130R, Monza Serraglio upstream/downstream).
    if (Rig.Spec.ExcludeStartM >= 0.0 && Rig.Spec.ExcludeEndM >= 0.0)
    {
        if (IsStationInInterval(Focus.StationM, Rig.Spec.ExcludeStartM, Rig.Spec.ExcludeEndM, TrackLenM)
            || IsStationInInterval(PredictedStationM, Rig.Spec.ExcludeStartM, Rig.Spec.ExcludeEndM, TrackLenM))
        {
            return true;
        }
    }

    // 2. Suzuka 3D Crossover analytical bridge slab guard.
    if (Survey->Crossover.bActive)
    {
        const auto& C = Survey->Crossover;
        const bool bCarInUnderpassNow = (Focus.StationM >= C.UnderpassStartM - 15.0 && Focus.StationM <= C.UnderpassEndM + 15.0);
        const bool bCarInUnderpassSoon = (PredictedStationM >= C.UnderpassStartM - 15.0 && PredictedStationM <= C.UnderpassEndM + 15.0);
        if (bCarInUnderpassNow || bCarInUnderpassSoon)
        {
            // High rig sitting above overpass soffit cannot safely view underpass traffic!
            if (CamPosCm.Z > C.OverpassSoffitZCm - Tuning.OverpassSoffitMarginCm)
            {
                return true;
            }
            if (DoesSegmentIntersectCrossoverBridge(C, CamPosCm, CurrentRoofCm)
                || DoesSegmentIntersectCrossoverBridge(C, CamPosCm, TargetRoofCm))
            {
                return true;
            }
        }
    }

    // 2b. Non-drivable overhead structure guard (e.g. Monza Sopraelevata viaduct, WITHOUT requiring Crossover.bActive == true!).
    for (const TourCircuit::FOverheadStructureZone& Zone : Survey->OverheadStructures)
    {
        if (DoesSegmentIntersectOverheadStructure(Zone, CamPosCm, CurrentRoofCm)
            || DoesSegmentIntersectOverheadStructure(Zone, CamPosCm, BridgeTargetRoofCm))
        {
            return true;
        }
        const double ZoneMidM = 0.5 * (Zone.StartM + Zone.EndM);
        const double ZoneHalfSpanM = 0.5 * FMath::Abs(Zone.EndM - Zone.StartM) + 15.0;
        const bool bCarInZoneNow = FMath::Abs(CircularDeltaM(Focus.StationM, ZoneMidM, TrackLenM)) <= ZoneHalfSpanM;
        const bool bCarInZoneSoon = FMath::Abs(CircularDeltaM(BridgePredictedStationM, ZoneMidM, TrackLenM)) <= ZoneHalfSpanM;
        if (bCarInZoneNow || bCarInZoneSoon)
        {
            if (CamPosCm.Z > Zone.SoffitZCm - Tuning.OverpassSoffitMarginCm)
            {
                return true;
            }
        }
    }

    // 3. Undulating 3D terrain crest guard (e.g., Spa Eau Rouge -> Raidillon +16.8% blind crest).
    if (Survey->HasElevationVariation() && Survey->ElevationFallback.IsValid())
    {
        bool bInUnderpass = Survey->Crossover.bActive
            && (Focus.StationM >= Survey->Crossover.UnderpassStartM - 25.0 && Focus.StationM <= Survey->Crossover.UnderpassEndM + 25.0);
        if (!bInUnderpass)
        {
            for (const TourCircuit::FOverheadStructureZone& Zone : Survey->OverheadStructures)
            {
                const double ZoneMidM = 0.5 * (Zone.StartM + Zone.EndM);
                const double ZoneHalfSpanM = 0.5 * FMath::Abs(Zone.EndM - Zone.StartM) + 25.0;
                if (FMath::Abs(CircularDeltaM(Focus.StationM, ZoneMidM, TrackLenM)) <= ZoneHalfSpanM)
                {
                    bInUnderpass = true;
                    break;
                }
            }
        }
        if (!bInUnderpass)
        {
            static constexpr double SampleTs[3] = { 0.30, 0.55, 0.78 };
            for (double T : SampleTs)
            {
                const FVector P = FMath::Lerp(CamPosCm, TargetRoofCm, T);
                if (Survey->Crossover.bActive && Survey->Crossover.AabbCm.bIsValid
                    && Survey->Crossover.AabbCm.IsInsideOrOn(FVector2D(P.X, P.Y)))
                {
                    continue;
                }
                double TerrainM = 0.0;
                if (Survey->ElevationFallback.SampleHeightM(P.X, P.Y, TerrainM))
                {
                    // Sightline genuinely penetrates intervening terrain crest (>25 cm below coarse terrain grid).
                    if (P.Z < TerrainM * 100.0 - 25.0)
                    {
                        return true;
                    }
                }
            }
        }
    }

    return false;
}

double FTourTvDirector::ComputeRigScore(
    int32 RigIdx,
    const FTourTvDirectorInput& In,
    bool bBattleNearby,
    bool bStandingStartHold,
    bool bIsCurrentRig,
    double TrackLenM,
    bool bEmergencyOcclusion) const
{
    const FResolvedRig& Rig = Rigs[RigIdx];
    const FTourTvCameraRig& Spec = Rig.Spec;

    FVector DummyVel;
    const FVector CamPosCm = EvaluateRigPositionCm(RigIdx, bIsCurrentRig ? DriftElapsedS : 0.0, In.Focus.StationM, DummyVel);
    const double DistM = FVector::Dist(CamPosCm, In.Focus.WorldPosCm) * 0.01;
    const double EffectiveMaxRangeM = (bEmergencyOcclusion && Spec.bIsBackupSafe)
        ? FMath::Max(Spec.MaxRangeM, 850.0)
        : Spec.MaxRangeM;
    if (!FMath::IsFinite(DistM) || DistM > EffectiveMaxRangeM)
    {
        return -1000.0;
    }

    // Hard analytical LOS / exclusion check (Suzuka underpass & Spa crest guard).
    if (IsAnalyticalLosBlocked(RigIdx, CamPosCm, In.Focus, Tuning.BridgeEarlyCutLeadS))
    {
        return -1000.0;
    }

    // 1. Zone coverage score W_zone (0..40)
    double WZone = 0.0;
    const bool bInZone = IsStationInInterval(In.Focus.StationM, Spec.EnterStationM, Spec.ExitStationM, TrackLenM);
    if (bInZone)
    {
        const double RemExitM = DistanceToExitM(In.Focus.StationM, Spec.EnterStationM, Spec.ExitStationM, TrackLenM);
        const double PeakDistM = FMath::Abs(CircularDeltaM(In.Focus.StationM, Spec.PeakStationM, TrackLenM));
        const double SigmaM = FMath::Max(60.0, 0.35 * FMath::Abs(CircularDeltaM(Spec.EnterStationM, Spec.ExitStationM, TrackLenM)));
        const double Gauss = FMath::Exp(-0.5 * FMath::Square(PeakDistM / SigmaM));
        WZone = 25.0 + 15.0 * Gauss;
        if (RemExitM >= 0.0 && RemExitM < 25.0)
        {
            WZone *= (RemExitM / 25.0);
        }
    }
    else
    {
        // Outside zone: backup-safe rigs still receive modest fallback utility if in range.
        WZone = Spec.bIsBackupSafe ? 6.0 : -18.0;
    }

    // 2. Distance comfort score W_dist (0..25)
    double WDist = 0.0;
    if (DistM < 9.0)
    {
        WDist = -15.0 + 25.0 * FMath::Clamp(DistM / 9.0, 0.0, 1.0);
    }
    else if (DistM <= 110.0)
    {
        const double NearRamp = FMath::Clamp((DistM - 9.0) / 9.0, 0.0, 1.0);
        WDist = 15.0 + 10.0 * NearRamp;
    }
    else
    {
        const double FarStart = FMath::Min(110.0, 0.85 * Spec.MaxRangeM);
        const double FarSpan = FMath::Max(10.0, Spec.MaxRangeM - FarStart);
        const double FarAlpha = FMath::Clamp((DistM - FarStart) / FarSpan, 0.0, 1.0);
        WDist = 25.0 * (1.0 - FarAlpha * FarAlpha);
    }

    // 3. Shot-type alternating rhythm bonus W_rhythm (-12..+12)
    //    Ignored on focus-car switches (new car is at a completely different circuit sector).
    double WRhythm = 0.0;
    if (!bPendingFocusCut && Rigs.IsValidIndex(ActiveRigIndex) && !bIsCurrentRig)
    {
        const ETourTvShotType CurType = Rigs[ActiveRigIndex].Spec.ShotType;
        if (Spec.ShotType == CurType)
        {
            WRhythm = -10.0;
        }
        else if (TourTvDirectorInternal::IsClassicTransition(CurType, Spec.ShotType))
        {
            WRhythm = +12.0;
        }
        else
        {
            WRhythm = +5.0;
        }
    }

    // 4. 180-degree screen-direction axis continuity W_axis (-8..+8)
    double WAxis = 0.0;
    if (!bPendingFocusCut && Rigs.IsValidIndex(ActiveRigIndex) && !bIsCurrentRig && In.Focus.SpeedMps > 4.0)
    {
        if (Spec.ShotType == ETourTvShotType::ElevatedSweep
            || Rigs[ActiveRigIndex].Spec.ShotType == ETourTvShotType::ElevatedSweep)
        {
            WAxis = +8.0; // Neutral crane/aerial shot naturally resets the 180-deg line of action
        }
        else if (FMath::Abs(LastScreenDirSign) > 0.5)
        {
            const FVector LookDir = (In.Focus.WorldPosCm - CamPosCm).GetSafeNormal();
            const FVector CamRight = (FVector::UpVector ^ LookDir).GetSafeNormal();
            const double CandScreenSign = FMath::Sign(FVector::DotProduct(In.Focus.WorldVelMps, CamRight));
            if (CandScreenSign * LastScreenDirSign >= 0.0)
            {
                WAxis = +8.0;
            }
            else
            {
                // Allow axis crossing naturally at S-bend curvature reversals or hairpins (>120 deg).
                bool bNaturalAxisReset = false;
                if (Survey.IsValid())
                {
                    for (const TourCircuit::FBendSpec& B : Survey->Bends)
                    {
                        const double BendMidM = 0.5 * (B.EntryCm + B.ExitCm) * 0.01;
                        if (FMath::Abs(CircularDeltaM(In.Focus.StationM, BendMidM, TrackLenM)) < 85.0
                            && FMath::Abs(FMath::RadiansToDegrees(B.SignedAngleRad)) >= 110.0)
                        {
                            bNaturalAxisReset = true;
                            break;
                        }
                    }
                }
                WAxis = bNaturalAxisReset ? +4.0 : -8.0;
            }
        }
    }

    // 5. Two-car battle framing preference W_battle (0..+10)
    double WBattle = 0.0;
    if (bBattleNearby)
    {
        switch (Spec.ShotType)
        {
        case ETourTvShotType::ApexPan:       WBattle = +10.0; break;
        case ETourTvShotType::ElevatedSweep: WBattle = +9.0;  break;
        case ETourTvShotType::FrontApproach: WBattle = +7.0;  break;
        case ETourTvShotType::RearReceding:  WBattle = +4.0;  break;
        case ETourTvShotType::LowKerb:       WBattle = -6.0;  break; // Avoid foreground car blocking trailing car
        }
    }

    // 6. Standing-start preference: lock start straight FrontApproach during 5-red-lights hold.
    double WStart = 0.0;
    if (bStandingStartHold)
    {
        if (Spec.ShotType == ETourTvShotType::FrontApproach && bInZone)
        {
            WStart = +28.0;
        }
    }

    // 7. In-place dwell hysteresis bonus W_hyst (+18 while fresh, smoothly decays past MaxDwellS).
    double WHyst = 0.0;
    if (bIsCurrentRig)
    {
        if (DwellS < Tuning.MaxDwellS)
        {
            WHyst = 18.0;
        }
        else
        {
            // Decay aggressively past MaxDwellS so static rigs always yield to a fresh angle.
            WHyst = -20.0 - 18.0 * (DwellS - Tuning.MaxDwellS);
        }
    }

    // 8. Occlusion blacklist penalty P_occ (-100 while cooling down).
    const double POcc = IsRigBlacklisted(RigIdx) ? 100.0 : 0.0;

    // 9. Priority boost: curated landmark rigs >= 1.0 win during normal clear driving;
    //    procedural emergency backup rigs (PriorityWeight < 0.5) yield unless occlusion triggers.
    const double PriorityBoost = (Spec.PriorityWeight - 1.0f) * 35.0;

    return WZone + WDist + WRhythm + WAxis + WBattle + WStart + WHyst + PriorityBoost - POcc;
}

int32 FTourTvDirector::SelectBestRig(
    const FTourTvDirectorInput& In,
    bool bBattleNearby,
    bool bEmergencyOcclusion,
    int32 ExcludeRigIdx,
    double TrackLenM) const
{
    struct FCand
    {
        int32 Index = INDEX_NONE;
        double Score = -1.e9;
    };
    TArray<FCand, TInlineAllocator<32>> Candidates;
    Candidates.Reserve(Rigs.Num());

    for (int32 I = 0; I < Rigs.Num(); ++I)
    {
        if (I == ExcludeRigIdx) continue;
        double Score = ComputeRigScore(I, In, bBattleNearby, In.bStandingStartHold, I == ActiveRigIndex, TrackLenM, bEmergencyOcclusion);
        if (bEmergencyOcclusion && Rigs[I].Spec.bIsBackupSafe)
        {
            // Strongly prefer pre-verified bIsBackupSafe high-visibility sweep rigs on occlusion escape.
            Score += 55.0;
        }
        Candidates.Add({ I, Score });
    }

    Candidates.Sort([](const FCand& A, const FCand& B) { return A.Score > B.Score; });

    if (bEmergencyOcclusion && In.LosPrecheck.IsBound())
    {
        const FVector TargetRoofCm = In.Focus.WorldPosCm + FVector(0.0, 0.0, 115.0);
        const int32 CheckCount = FMath::Min(Candidates.Num(), 3);
        for (int32 K = 0; K < CheckCount; ++K)
        {
            if (Candidates[K].Score <= -500.0) break;
            FVector DummyVel;
            const FVector CandCamCm = EvaluateRigPositionCm(Candidates[K].Index, 0.0, In.Focus.StationM, DummyVel);
            if (In.LosPrecheck.IsClear(CandCamCm, TargetRoofCm))
            {
                return Candidates[K].Index;
            }
        }
    }

    if (!Candidates.IsEmpty() && Candidates[0].Score > -500.0)
    {
        return Candidates[0].Index;
    }

    // Ultimate fallback: pick closest non-excluded rig (preferring bIsBackupSafe) so camera never drops out.
    int32 BestIdx = INDEX_NONE;
    double BestDist = 1.e12;
    for (int32 I = 0; I < Rigs.Num(); ++I)
    {
        if (I == ExcludeRigIdx) continue;
        FVector DummyVel;
        const FVector Pos = EvaluateRigPositionCm(I, 0.0, In.Focus.StationM, DummyVel);
        if (IsAnalyticalLosBlocked(I, Pos, In.Focus, 0.0)) continue;
        double D = FVector::Dist(Pos, In.Focus.WorldPosCm);
        if (Rigs[I].Spec.bIsBackupSafe) D *= 0.65;
        if (D < BestDist)
        {
            BestDist = D;
            BestIdx = I;
        }
    }
    if (BestIdx == INDEX_NONE && !Rigs.IsEmpty())
    {
        BestIdx = (ExcludeRigIdx == 0 && Rigs.Num() > 1) ? 1 : 0;
    }
    return BestIdx;
}

void FTourTvDirector::UpdateBattleTracking(
    const FTourTvDirectorInput& In,
    double Dt,
    double TrackLenM,
    const FTourTvCarSnapshot*& OutRival)
{
    OutRival = nullptr;
    if (BattleRivalLockRemainingS > 0.0 && Dt > 0.0)
    {
        BattleRivalLockRemainingS = FMath::Max(0.0, BattleRivalLockRemainingS - Dt);
    }

    const double SearchDistM = bBattleLatched ? Tuning.BattleExitDistM : Tuning.BattleEnterDistM;

    const FTourTvCarSnapshot* BestRival = nullptr;
    const FTourTvCarSnapshot* CurrentLockedRival = nullptr;
    double BestScore = 1.e9;

    for (const FTourTvCarSnapshot& R : In.Rivals)
    {
        if (R.CarIndex == In.Focus.CarIndex) continue;
        const double DistM = FVector::Dist(R.WorldPosCm, In.Focus.WorldPosCm) * 0.01;
        if (!FMath::IsFinite(DistM) || DistM > SearchDistM) continue;

        if (R.CarIndex == ActiveBattleRivalIndex)
        {
            CurrentLockedRival = &R;
        }

        double WeightedDist = DistM;
        if (TourTvDirectorInternal::IsRacecraftBattleState(R.RacecraftState)
            || TourTvDirectorInternal::IsRacecraftBattleState(In.Focus.RacecraftState))
        {
            WeightedDist *= 0.80;
        }
        if (R.CarIndex == ActiveBattleRivalIndex)
        {
            WeightedDist -= Tuning.BattleRivalStickinessM; // -3.0 m hysteresis preventing 3-5 car chicane accordion jitter
        }
        if (WeightedDist < BestScore)
        {
            BestScore = WeightedDist;
            BestRival = &R;
        }
    }

    // Enforce 0.6 s minimum secondary-rival lock while the locked rival remains inside the battle envelope.
    if (CurrentLockedRival && BattleRivalLockRemainingS > 0.0 && BestRival != CurrentLockedRival)
    {
        BestRival = CurrentLockedRival;
    }

    if (BestRival)
    {
        if (BestRival->CarIndex != ActiveBattleRivalIndex)
        {
            BattleRivalLockRemainingS = Tuning.BattleRivalMinLockS;
        }
        bBattleLatched = true;
        ActiveBattleRivalIndex = BestRival->CarIndex;
        OutRival = BestRival;
    }
    else
    {
        bBattleLatched = false;
        ActiveBattleRivalIndex = INDEX_NONE;
        BattleRivalLockRemainingS = 0.0;
    }

    const double TargetBlend = bBattleLatched ? 1.0 : 0.0;
    const double Tau = bBattleLatched ? Tuning.BattleRiseTauS : Tuning.BattleFallTauS;
    const double Alpha = (Dt > 0.0) ? (1.0 - FMath::Exp(-Dt / FMath::Max(1.e-3, Tau))) : 1.0;
    BattleBlend = FMath::Clamp(FMath::Lerp(BattleBlend, TargetBlend, Alpha), 0.0, 1.0);
    if (BattleBlend < 1.e-3 && !bBattleLatched) BattleBlend = 0.0;
}

double FTourTvDirector::ComputeTargetFovDeg(
    const FResolvedRig& Rig,
    const FVector& CamPosCm,
    const FVector& CamFwd,
    const FVector& CamRight,
    const FVector& CamUp,
    const FTourTvCarSnapshot& Focus,
    const FTourTvCarSnapshot* Rival,
    double CurBattleBlend) const
{
    const double DistM = FMath::Max(6.0, FVector::Dist(CamPosCm, Focus.WorldPosCm) * 0.01);
    // Effective 3D visual vehicle extent (m) for broadcast telephoto compression (24 deg far -> 44-58 deg near).
    const double EffectiveHeightM = FMath::Clamp(Focus.RoofHeightM * 2.35, 2.75, 3.45);
    const double TargetVfovRad = 2.0 * FMath::Atan(EffectiveHeightM / (2.0 * DistM * Tuning.TargetCarScreenFrac));
    const double TanHalfV = FMath::Tan(0.5 * TargetVfovRad);
    const double SoloHFovDeg = 2.0 * FMath::RadiansToDegrees(FMath::Atan(TanHalfV * Tuning.ReferenceAspectRatio));

    const double RigMin = FMath::Max(double(Tuning.GlobalMinFovDeg), double(Rig.Spec.MinFovDeg));
    const double RigMax = FMath::Min(double(Tuning.GlobalSoloMaxFovDeg), double(Rig.Spec.MaxFovDeg));
    double TargetFovDeg = FMath::Clamp(SoloHFovDeg, RigMin, FMath::Max(RigMin, RigMax));

    // Smooth FOV pre-widening for d < 90 m at high speed so 315+ kph cars smoothly open out of 24 deg
    // telephoto before hitting the 53.5 m cliff (eliminates Rettifilo braking FOV whiplash).
    if (DistM < 90.0 && Focus.SpeedMps > 45.0)
    {
        const FVector ToCamDir = (CamPosCm - Focus.WorldPosCm).GetSafeNormal();
        const double ClosingSpeedMps = FMath::Max(0.0, FVector::DotProduct(Focus.WorldVelMps, ToCamDir));
        const double EffectiveSpeedMps = FMath::Max(Focus.SpeedMps, ClosingSpeedMps);
        const double SpeedBlend = FMath::Clamp((EffectiveSpeedMps - 45.0) / 35.0, 0.0, 1.0);
        const double ProxAlpha = 1.0 - FMath::SmoothStep(26.0, 90.0, DistM);
        const double PreWideCeiling = FMath::Min(RigMax, RigMin + 14.0);
        const double PreWideFovDeg = FMath::Lerp(RigMin, PreWideCeiling, ProxAlpha * SpeedBlend);
        TargetFovDeg = FMath::Max(TargetFovDeg, PreWideFovDeg);
    }

    if (Rival && CurBattleBlend > 1.e-3)
    {
        const double SafeSpanFrac = FMath::Max(0.20, 1.0 - 2.0 * Tuning.BattleMarginFrac); // 0.72 for 14% margins
        const double CarRadiusCm = Tuning.BattleCarRadiusM * 100.0;
        const double CarVertRadiusCm = 140.0;

        auto ReqTanHalfHForCar = [&](const FVector& PosCm) -> double
        {
            const FVector Delta = PosCm - CamPosCm;
            const double Z = FMath::Max(250.0, FVector::DotProduct(Delta, CamFwd));
            const double X = FMath::Abs(FVector::DotProduct(Delta, CamRight));
            const double Y = FMath::Abs(FVector::DotProduct(Delta, CamUp));
            const double ReqH = (X + CarRadiusCm) / (Z * SafeSpanFrac);
            const double ReqVAsH = Tuning.ReferenceAspectRatio * ((Y + CarVertRadiusCm) / (Z * SafeSpanFrac));
            return FMath::Max(ReqH, ReqVAsH);
        };

        const double MaxTanH = FMath::Max(
            ReqTanHalfHForCar(Focus.WorldPosCm + FVector(0.0, 0.0, 65.0)),
            ReqTanHalfHForCar(Rival->WorldPosCm + FVector(0.0, 0.0, 65.0)));
        const double BattleHFovDeg = 2.0 * FMath::RadiansToDegrees(FMath::Atan(MaxTanH));
        const double BlendedBattleFov = FMath::Lerp(TargetFovDeg, FMath::Max(TargetFovDeg, BattleHFovDeg), CurBattleBlend);
        const double BattleCeiling = FMath::Min(double(Tuning.GlobalBattleMaxFovDeg),
            FMath::Max(RigMax + 8.0, BattleHFovDeg));
        TargetFovDeg = FMath::Clamp(BlendedBattleFov, RigMin, FMath::Max(RigMin, BattleCeiling));
    }

    return FMath::Clamp(TargetFovDeg, double(Tuning.GlobalMinFovDeg), double(Tuning.GlobalBattleMaxFovDeg));
}

void FTourTvDirector::CommitRigCut(int32 NewRigIdx, const FTourTvDirectorInput& In, double TrackLenM)
{
    ActiveRigIndex = NewRigIdx;
    DwellS = 0.0;
    TimeSinceLastCutS = 0.0;
    OccludedAccumS = 0.0;
    DriftElapsedS = 0.0;
    BattleRivalLockRemainingS = 0.0;
    bPendingFocusCut = false;
    bHasAim = false; // Snap gimbal immediately on cut frame (zero 1-frame interpolation smear!)
}

FTourTvDirectorOutput FTourTvDirector::Update(const FTourTvDirectorInput& In)
{
    FTourTvDirectorOutput Out;
    if (Rigs.IsEmpty())
    {
        LastOutput = Out;
        return Out;
    }

    const double Dt = (FMath::IsFinite(In.Dt) && In.Dt > 0.0) ? FMath::Min(In.Dt, 0.1) : (1.0 / 60.0);
    const double TrackLenM = (Survey.IsValid() && Survey->LengthCm > 100.0) ? (Survey->LengthCm * 0.01) : 5000.0;
    ClockS += Dt;
    TimeSinceLastCutS += Dt;

    // 1. Evaluate 2-car battle proximity & hysteresis blend.
    const FTourTvCarSnapshot* BattleRival = nullptr;
    UpdateBattleTracking(In, Dt, TrackLenM, BattleRival);
    const bool bBattleNearby = (BattleRival != nullptr) || (BattleBlend > 0.25);

    // 2. Evaluate cut triggers (Focus-car change, manual force cut, Layer-1/2 occlusion, range/exit/pass-by, normal score).
    bool bCutThisFrame = false;
    if (!Rigs.IsValidIndex(ActiveRigIndex) || bPendingFocusCut)
    {
        const int32 Best = SelectBestRig(In, bBattleNearby, false, INDEX_NONE, TrackLenM);
        CommitRigCut(Best, In, TrackLenM);
        bCutThisFrame = true;
    }
    else
    {
        DwellS += Dt;
        DriftElapsedS += Dt;

        FVector CurVelMps;
        const FVector CurCamPosCm = EvaluateRigPositionCm(ActiveRigIndex, DriftElapsedS, In.Focus.StationM, CurVelMps);
        const double CurDistM = FVector::Dist(CurCamPosCm, In.Focus.WorldPosCm) * 0.01;
        const FResolvedRig& CurRig = Rigs[ActiveRigIndex];

        const bool bAnalyticalBlocked = IsAnalyticalLosBlocked(ActiveRigIndex, CurCamPosCm, In.Focus, Tuning.BridgeEarlyCutLeadS);
        if (In.bCurrentRigOccluded)
        {
            OccludedAccumS += Dt;
        }
        else
        {
            OccludedAccumS = FMath::Max(0.0, OccludedAccumS - Dt * 2.5);
        }

        const bool bLayer2OcclusionCut = (OccludedAccumS >= Tuning.OcclusionTriggerS)
            && (TimeSinceLastCutS >= Tuning.EmergencyCutCooldownS);
        const bool bLayer1EmergencyCut = bAnalyticalBlocked
            && (TimeSinceLastCutS >= Tuning.EmergencyCutCooldownS);
        const bool bRangeExceeded = !FMath::IsFinite(CurDistM) || (CurDistM > CurRig.Spec.MaxRangeM);
        const bool bExitedZone = !IsStationInInterval(In.Focus.StationM, CurRig.Spec.EnterStationM, CurRig.Spec.ExitStationM, TrackLenM);

        // Detect high-speed pass-by behind FrontApproach camera (>135 deg receding past rig).
        bool bFrontPassedBy = false;
        if (CurRig.Spec.ShotType == ETourTvShotType::FrontApproach && In.Focus.SpeedMps > 12.0 && CurDistM > 14.0)
        {
            const FVector ToCarDir = (In.Focus.WorldPosCm - CurCamPosCm).GetSafeNormal2D();
            const FVector VelDir = In.Focus.WorldVelMps.GetSafeNormal2D();
            const double PassDot = FVector::DotProduct(ToCarDir, VelDir);
            // Relax pass-by min dwell to 1.6 s at 250+ kph (> 70 m/s) so high-speed FrontApproach cuts cleanly.
            const double PassMinDwellS = (In.Focus.SpeedMps > 70.0) ? 1.6 : Tuning.LowKerbMinDwellS;
            bFrontPassedBy = (PassDot > 0.78) && (DwellS >= PassMinDwellS);
        }

        const double ActiveMinDwell = (CurRig.Spec.ShotType == ETourTvShotType::LowKerb)
            ? Tuning.LowKerbMinDwellS
            : Tuning.MinDwellS;

        if (In.bForceCutNextRig)
        {
            const int32 NextIdx = SelectBestRig(In, bBattleNearby, false, ActiveRigIndex, TrackLenM);
            if (NextIdx != INDEX_NONE && NextIdx != ActiveRigIndex)
            {
                CommitRigCut(NextIdx, In, TrackLenM);
                bCutThisFrame = true;
            }
        }
        else if (bLayer2OcclusionCut || bLayer1EmergencyCut)
        {
            if (BlacklistUntilS.IsValidIndex(ActiveRigIndex))
            {
                BlacklistUntilS[ActiveRigIndex] = ClockS + Tuning.BlacklistCooldownS;
            }
            const int32 EscapeIdx = SelectBestRig(In, bBattleNearby, /*bEmergencyOcclusion=*/true, ActiveRigIndex, TrackLenM);
            if (EscapeIdx != INDEX_NONE && EscapeIdx != ActiveRigIndex)
            {
                CommitRigCut(EscapeIdx, In, TrackLenM);
                bCutThisFrame = true;
            }
        }
        else if ((bRangeExceeded || bExitedZone) && DwellS >= Tuning.EmergencyCutCooldownS)
        {
            const int32 NextIdx = SelectBestRig(In, bBattleNearby, false, ActiveRigIndex, TrackLenM);
            if (NextIdx != INDEX_NONE && NextIdx != ActiveRigIndex)
            {
                CommitRigCut(NextIdx, In, TrackLenM);
                bCutThisFrame = true;
            }
        }
        else if (bFrontPassedBy)
        {
            const int32 NextIdx = SelectBestRig(In, bBattleNearby, false, ActiveRigIndex, TrackLenM);
            if (NextIdx != INDEX_NONE && NextIdx != ActiveRigIndex)
            {
                CommitRigCut(NextIdx, In, TrackLenM);
                bCutThisFrame = true;
            }
        }
        else if (DwellS >= ActiveMinDwell)
        {
            const double CurScore = ComputeRigScore(ActiveRigIndex, In, bBattleNearby, In.bStandingStartHold, true, TrackLenM);
            const int32 BestOther = SelectBestRig(In, bBattleNearby, false, ActiveRigIndex, TrackLenM);
            if (BestOther != INDEX_NONE && BestOther != ActiveRigIndex)
            {
                const double BestOtherScore = ComputeRigScore(BestOther, In, bBattleNearby, In.bStandingStartHold, false, TrackLenM);
                const double MarginThreshold = (DwellS >= Tuning.MaxDwellS) ? 0.0 : 4.0;
                if (BestOtherScore > CurScore + MarginThreshold)
                {
                    CommitRigCut(BestOther, In, TrackLenM);
                    bCutThisFrame = true;
                }
            }
        }
    }

    // 3. Compose exact world pose, lead-space aim, 2-car midpoint, and smooth telephoto optical zoom.
    const FResolvedRig& ActiveRig = Rigs[ActiveRigIndex];
    FVector CamVelMps = FVector::ZeroVector;
    const FVector CamPosCm = EvaluateRigPositionCm(ActiveRigIndex, DriftElapsedS, In.Focus.StationM, CamVelMps);

    // Lead-space framing: speed-adaptive MaxLeadDistM = Clamp(SpeedMps * 0.14, 8.0, 14.0) with FOV-aware
    // angular safety clamp (DistM * 0.48 * tan(HFOV/2)) so 315+ kph cars always have clean nose room
    // while remaining strictly inside the [0.15, 0.85] horizontal viewport safe band.
    const double LeadBattleScale = FMath::Lerp(1.0, 0.30, BattleBlend);
    const double FocusDistM = FMath::Max(6.0, FVector::Dist(CamPosCm, In.Focus.WorldPosCm) * 0.01);
    const double AdaptiveMaxLeadM = FMath::Clamp(In.Focus.SpeedMps * 0.14, Tuning.MaxLeadDistM, 14.0);
    const double RefFovDeg = bCutThisFrame
        ? FMath::Clamp(double(ActiveRig.Spec.MinFovDeg), double(Tuning.GlobalMinFovDeg), double(Tuning.GlobalSoloMaxFovDeg))
        : FMath::Clamp(ZoomFovSpring.Value, double(Tuning.GlobalMinFovDeg), double(Tuning.GlobalBattleMaxFovDeg));
    const double TanHalfRefH = FMath::Tan(FMath::DegreesToRadians(RefFovDeg * 0.5));
    const double CloseRangeLeadCapM = FMath::Max(2.0, FocusDistM * 0.48 * TanHalfRefH);
    const double FocusLeadM = FMath::Min(FMath::Min(AdaptiveMaxLeadM, CloseRangeLeadCapM), In.Focus.SpeedMps * ActiveRig.Spec.LeadTimeSec) * LeadBattleScale;
    const FVector FocusVelDir = (In.Focus.SpeedMps > 2.0) ? In.Focus.WorldVelMps.GetSafeNormal() : In.Focus.WorldForward.GetSafeNormal();
    const FVector FocusAimCm = In.Focus.WorldPosCm + FocusVelDir * (FocusLeadM * 100.0) + FVector(0.0, 0.0, 62.0);

    FVector TargetAimCm = FocusAimCm;
    FVector TargetVelMps = In.Focus.WorldVelMps;
    if (BattleRival && BattleBlend > 1.e-3)
    {
        const double RivalMaxLeadM = FMath::Clamp(BattleRival->SpeedMps * 0.14, Tuning.MaxLeadDistM, 14.0);
        const double RivalLeadM = FMath::Min(FMath::Min(RivalMaxLeadM, CloseRangeLeadCapM), BattleRival->SpeedMps * ActiveRig.Spec.LeadTimeSec * 0.85) * LeadBattleScale;
        const FVector RivalVelDir = (BattleRival->SpeedMps > 2.0) ? BattleRival->WorldVelMps.GetSafeNormal() : BattleRival->WorldForward.GetSafeNormal();
        const FVector RivalAimCm = BattleRival->WorldPosCm + RivalVelDir * (RivalLeadM * 100.0) + FVector(0.0, 0.0, 62.0);
        const FVector WeightedMidCm = FocusAimCm * Tuning.BattleFocusWeight + RivalAimCm * Tuning.BattleRivalWeight;
        TargetAimCm = FMath::Lerp(FocusAimCm, WeightedMidCm, BattleBlend);
        const FVector WeightedVelMps = In.Focus.WorldVelMps * Tuning.BattleFocusWeight + BattleRival->WorldVelMps * Tuning.BattleRivalWeight;
        TargetVelMps = FMath::Lerp(In.Focus.WorldVelMps, WeightedVelMps, BattleBlend);
    }

    const FVector RawAimDir = (TargetAimCm - CamPosCm).GetSafeNormal();
    if (bCutThisFrame || !bHasAim)
    {
        // Zero-smear hard cut: snap aim immediately on cut frame (never blend from previous rig!).
        SmoothedAimDir = RawAimDir.IsNearlyZero() ? FVector::ForwardVector : RawAimDir;
        bHasAim = true;
    }
    else
    {
        // Angular-velocity feedforward + adaptive Pan/Tilt servo damping (8 -> 16 rad/s at high angular rate)
        // so 315+ kph (90 m/s) Monza pass-bys stay locked inside UV.X in [0.15, 0.85] with zero 14-30 deg lag.
        const FVector RelPosM = (TargetAimCm - CamPosCm) * 0.01;
        const FVector RelVelMps = TargetVelMps - CamVelMps;
        const double DistSq2D = RelPosM.SizeSquared2D();
        const double DistSq3D = RelPosM.SizeSquared();

        double FeedforwardYawDeg = 0.0;
        double FeedforwardPitchDeg = 0.0;
        double AngRateRadS = 0.0;
        if (DistSq2D > 16.0 && DistSq3D > 16.0)
        {
            const double YawRateRadS = (RelPosM.X * RelVelMps.Y - RelPosM.Y * RelVelMps.X) / DistSq2D;
            const double R2 = FMath::Sqrt(DistSq2D);
            const double DR2Dt = (RelPosM.X * RelVelMps.X + RelPosM.Y * RelVelMps.Y) / R2;
            const double PitchRateRadS = (R2 * RelVelMps.Z - RelPosM.Z * DR2Dt) / DistSq3D;
            AngRateRadS = (RelPosM ^ RelVelMps).Size() / DistSq3D;

            constexpr double YawFeedforwardGain = 0.95;
            constexpr double PitchFeedforwardGain = 0.80;
            FeedforwardYawDeg = FMath::Clamp(
                FMath::RadiansToDegrees(YawRateRadS) * Dt * YawFeedforwardGain,
                -360.0 * Dt, 360.0 * Dt);
            FeedforwardPitchDeg = FMath::Clamp(
                FMath::RadiansToDegrees(PitchRateRadS) * Dt * PitchFeedforwardGain,
                -180.0 * Dt, 180.0 * Dt);
        }

        const double HighRateBlend = FMath::Clamp((AngRateRadS - 0.35) / 1.15, 0.0, 1.0);
        const double BasePanHz = double(ActiveRig.Spec.PanDampingHz);
        const double BaseTiltHz = double(ActiveRig.Spec.TiltDampingHz);
        const double AdaptivePanHz = FMath::Lerp(BasePanHz, FMath::Max(BasePanHz, 18.0), HighRateBlend);
        const double AdaptiveTiltHz = FMath::Lerp(BaseTiltHz, FMath::Max(BaseTiltHz, 14.0), HighRateBlend);

        const FRotator CurRot = SmoothedAimDir.Rotation();
        const FRotator TgtRot = RawAimDir.Rotation();
        const double PredYaw = CurRot.Yaw + FeedforwardYawDeg;
        const double PredPitch = FMath::Clamp(CurRot.Pitch + FeedforwardPitchDeg, -75.0, 45.0);
        const double PanAlpha = 1.0 - FMath::Exp(-AdaptivePanHz * Dt);
        const double TiltAlpha = 1.0 - FMath::Exp(-AdaptiveTiltHz * Dt);
        const double NewYaw = PredYaw + FRotator::NormalizeAxis(TgtRot.Yaw - PredYaw) * PanAlpha;
        const double NewPitch = FMath::Clamp(
            PredPitch + FRotator::NormalizeAxis(TgtRot.Pitch - PredPitch) * TiltAlpha,
            -75.0, 45.0);
        SmoothedAimDir = FRotator(NewPitch, NewYaw, 0.0).Vector().GetSafeNormal();
    }

    FRotator FinalRot = SmoothedAimDir.Rotation();
    FinalRot.Roll = 0.0; // Broadcast tripod/crane level horizon (zero Dutch tilt)

    const FRotationMatrix RotMat(FinalRot);
    const FVector CamFwd = RotMat.GetScaledAxis(EAxis::X);
    const FVector CamRight = RotMat.GetScaledAxis(EAxis::Y);
    const FVector CamUp = RotMat.GetScaledAxis(EAxis::Z);

    const double TargetFovDeg = ComputeTargetFovDeg(
        ActiveRig, CamPosCm, CamFwd, CamRight, CamUp, In.Focus, BattleRival, BattleBlend);
    if (bCutThisFrame)
    {
        ZoomFovSpring.Snap(TargetFovDeg);
    }
    else
    {
        const double PrevFovDeg = ZoomFovSpring.Value;
        ZoomFovSpring.Advance(TargetFovDeg, Tuning.ZoomSpringOmegaRadS, Dt);
        const double MaxDeltaDeg = Tuning.MaxZoomSlewDegPerS * Dt;
        const double ClampedFovDeg = FMath::Clamp(ZoomFovSpring.Value, PrevFovDeg - MaxDeltaDeg, PrevFovDeg + MaxDeltaDeg);
        if (ClampedFovDeg != ZoomFovSpring.Value)
        {
            ZoomFovSpring.Value = ClampedFovDeg;
            ZoomFovSpring.Velocity = FMath::Clamp(ZoomFovSpring.Velocity, -Tuning.MaxZoomSlewDegPerS, Tuning.MaxZoomSlewDegPerS);
        }
    }

    const float FinalFov = float(FMath::Clamp(
        ZoomFovSpring.Value,
        double(Tuning.GlobalMinFovDeg),
        double(Tuning.GlobalBattleMaxFovDeg)));

    // Record screen-direction axis continuity sign for next cut evaluation.
    if (In.Focus.SpeedMps > 4.0)
    {
        const double DirSign = FVector::DotProduct(In.Focus.WorldVelMps, CamRight);
        if (FMath::Abs(DirSign) > 0.5)
        {
            LastScreenDirSign = FMath::Sign(DirSign);
        }
    }

    Out.CamWorldPosCm = CamPosCm;
    Out.CamWorldRot = FinalRot;
    Out.CamWorldVelMps = bCutThisFrame ? FVector::ZeroVector : CamVelMps;
    Out.HorizontalFovDeg = FinalFov;
    Out.bCameraCutThisFrame = bCutThisFrame;
    Out.bValid = true;
    Out.ActiveRigIndex = ActiveRigIndex;
    Out.ActiveRigId = ActiveRig.Spec.RigId;
    Out.HudZoneLabel = FString(ActiveRig.Spec.HudZoneLabel);
    Out.ActiveShotType = ActiveRig.Spec.ShotType;
    Out.DwellSeconds = DwellS;
    Out.bTwoCarBattleActive = (BattleRival != nullptr && BattleBlend > 0.10);
    Out.BattleBlend = BattleBlend;
    Out.BattleRivalCarIndex = BattleRival ? BattleRival->CarIndex : INDEX_NONE;
    Out.AimWorldPosCm = TargetAimCm;

    LastOutput = Out;
    SyncSnapshot(In, Out, ActiveRig.Spec.HudZoneLabel);
    return Out;
}

bool FTourTvDirector::ForceSelectRigById(FName RigId, const FTourTvDirectorInput& In, FTourTvDirectorOutput& Out)
{
    for (int32 I = 0; I < Rigs.Num(); ++I)
    {
        if (Rigs[I].Spec.RigId == RigId)
        {
            const double TrackLenM = (Survey.IsValid() && Survey->LengthCm > 100.0) ? (Survey->LengthCm * 0.01) : 5000.0;
            CommitRigCut(I, In, TrackLenM);

            // Compose pose directly on the requested rig without letting Update() override it.
            FTourTvDirectorInput HoldIn = In;
            HoldIn.bForceCutNextRig = false;
            HoldIn.bCurrentRigOccluded = false;
            HoldIn.Dt = 1.0 / 60.0;

            const FResolvedRig& ActiveRig = Rigs[ActiveRigIndex];
            FVector CamVelMps = FVector::ZeroVector;
            const FVector CamPosCm = EvaluateRigPositionCm(ActiveRigIndex, 0.0, HoldIn.Focus.StationM, CamVelMps);

            const FTourTvCarSnapshot* BattleRival = nullptr;
            UpdateBattleTracking(HoldIn, 0.5, TrackLenM, BattleRival);

            const double FocusDistM = FMath::Max(6.0, FVector::Dist(CamPosCm, HoldIn.Focus.WorldPosCm) * 0.01);
            const double AdaptiveMaxLeadM = FMath::Clamp(HoldIn.Focus.SpeedMps * 0.14, Tuning.MaxLeadDistM, 14.0);
            const double CloseRangeLeadCapM = FMath::Max(3.5, FocusDistM * 0.22);
            const double FocusLeadM = FMath::Min(FMath::Min(AdaptiveMaxLeadM, CloseRangeLeadCapM), HoldIn.Focus.SpeedMps * ActiveRig.Spec.LeadTimeSec);
            const FVector FocusVelDir = (HoldIn.Focus.SpeedMps > 2.0) ? HoldIn.Focus.WorldVelMps.GetSafeNormal() : HoldIn.Focus.WorldForward.GetSafeNormal();
            const FVector FocusAimCm = HoldIn.Focus.WorldPosCm + FocusVelDir * (FocusLeadM * 100.0) + FVector(0.0, 0.0, 62.0);
            FVector TargetAimCm = FocusAimCm;
            if (BattleRival && BattleBlend > 1.e-3)
            {
                const FVector RivalAimCm = BattleRival->WorldPosCm + FVector(0.0, 0.0, 62.0);
                TargetAimCm = FMath::Lerp(FocusAimCm, FocusAimCm * Tuning.BattleFocusWeight + RivalAimCm * Tuning.BattleRivalWeight, BattleBlend);
            }

            SmoothedAimDir = (TargetAimCm - CamPosCm).GetSafeNormal();
            bHasAim = true;
            FRotator FinalRot = SmoothedAimDir.Rotation();
            FinalRot.Roll = 0.0;
            const FRotationMatrix RotMat(FinalRot);
            const double TargetFov = ComputeTargetFovDeg(
                ActiveRig, CamPosCm,
                RotMat.GetScaledAxis(EAxis::X), RotMat.GetScaledAxis(EAxis::Y), RotMat.GetScaledAxis(EAxis::Z),
                HoldIn.Focus, BattleRival, BattleBlend);
            ZoomFovSpring.Snap(TargetFov);

            Out = {};
            Out.CamWorldPosCm = CamPosCm;
            Out.CamWorldRot = FinalRot;
            Out.CamWorldVelMps = FVector::ZeroVector;
            Out.HorizontalFovDeg = float(TargetFov);
            Out.bCameraCutThisFrame = true;
            Out.bValid = true;
            Out.ActiveRigIndex = ActiveRigIndex;
            Out.ActiveRigId = ActiveRig.Spec.RigId;
            Out.HudZoneLabel = FString(ActiveRig.Spec.HudZoneLabel);
            Out.ActiveShotType = ActiveRig.Spec.ShotType;
            Out.DwellSeconds = 0.0;
            Out.bTwoCarBattleActive = (BattleRival != nullptr && BattleBlend > 0.10);
            Out.BattleBlend = BattleBlend;
            Out.BattleRivalCarIndex = BattleRival ? BattleRival->CarIndex : INDEX_NONE;
            Out.AimWorldPosCm = TargetAimCm;
            LastOutput = Out;
            SyncSnapshot(HoldIn, Out, ActiveRig.Spec.HudZoneLabel);
            return true;
        }
    }
    return false;
}

TArray<FTourTvCameraRig> FTourTvDirector::GenerateBackupSafeRigs(const TourCircuit::FTourCircuitSurvey& InSurvey)
{
    TArray<FTourTvCameraRig> Backups;
    const double LenM = InSurvey.LengthCm * 0.01;
    if (LenM < 300.0 || InSurvey.NumSamples() < 16) return Backups;

    const int32 NumBackups = FMath::Clamp(FMath::RoundToInt(LenM / 1200.0), 4, 6);
    Backups.Reserve(NumBackups);
    const double StepM = LenM / double(NumBackups);

    static const TCHAR* BackupLabels[6] = {
        TEXT("SECTOR 1 CRANE"),
        TEXT("SECTOR 1 HIGH"),
        TEXT("SECTOR 2 CRANE"),
        TEXT("SECTOR 2 HIGH"),
        TEXT("SECTOR 3 CRANE"),
        TEXT("SECTOR 3 HIGH")
    };

    for (int32 K = 0; K < NumBackups; ++K)
    {
        double CenterM = TourTvDirectorInternal::WrapStationM((double(K) + 0.5) * StepM, LenM);
        // Keep elevated backup rigs out of Suzuka's crossover underpass zone.
        if (InSurvey.Crossover.bActive
            && CenterM >= InSurvey.Crossover.UnderpassStartM - 60.0
            && CenterM <= InSurvey.Crossover.UnderpassEndM + 60.0)
        {
            CenterM = TourTvDirectorInternal::WrapStationM(InSurvey.Crossover.UnderpassEndM + 120.0, LenM);
        }

        const int32 SampleIdx = InSurvey.SampleIndex(CenterM * 100.0);
        const double SideSign = (K % 2 == 0) ? 1.0 : -1.0;
        const double WallM = InSurvey.Wall(SampleIdx, SideSign > 0.0 ? 1 : 0) * 0.01;
        const double LatM = SideSign * FMath::Clamp(WallM + 4.0, 16.0, 28.0);

        FTourTvCameraRig R;
        R.RigId = FName(*FString::Printf(TEXT("PROC_BACKUP_%02d"), K + 1));
        R.HudZoneLabel = BackupLabels[K % 6];
        R.ShotType = ETourTvShotType::ElevatedSweep;
        R.EnterStationM = TourTvDirectorInternal::WrapStationM(CenterM - 0.55 * StepM, LenM);
        R.ExitStationM = TourTvDirectorInternal::WrapStationM(CenterM + 0.55 * StepM, LenM);
        R.PeakStationM = CenterM;
        R.AnchorStationM = CenterM;
        R.LateralOffsetM = LatM;
        R.HeightAboveRoadM = 17.5;
        R.MinFovDeg = 34.0f;
        R.MaxFovDeg = 54.0f;
        R.MaxRangeM = FMath::Clamp(0.65 * StepM, 260.0, 480.0);
        R.PanDampingHz = 6.5f;
        R.TiltDampingHz = 6.0f;
        R.LeadTimeSec = 0.25;
        R.DriftVelMps = FVector(0.9, 0.0, 0.0);
        R.MaxDriftDistM = 6.0;
        R.PriorityWeight = 0.35f; // Strictly yields to curated rigs during normal clear driving; preferred on emergency occlusion!
        R.bIsBackupSafe = true;
        if (InSurvey.Crossover.bActive)
        {
            R.ExcludeStartM = InSurvey.Crossover.UnderpassStartM - 15.0;
            R.ExcludeEndM = InSurvey.Crossover.UnderpassEndM + 15.0;
        }
        Backups.Add(R);
    }
    return Backups;
}

TArray<FTourTvCameraRig> FTourTvDirector::GenerateProceduralRigs(const TourCircuit::FTourCircuitSurvey& InSurvey)
{
    TArray<FTourTvCameraRig> Out;
    const double LenM = InSurvey.LengthCm * 0.01;
    if (LenM < 200.0 || InSurvey.NumSamples() < 16) return Out;

    // Partition circuit into ~320 m broadcast beats with generous overlap for 100% circular coverage.
    const int32 BeatCount = FMath::Clamp(FMath::RoundToInt(LenM / 320.0), 6, 28);
    const double BeatLenM = LenM / double(BeatCount);
    const double OverlapM = FMath::Clamp(0.18 * BeatLenM, 30.0, 75.0);
    Out.Reserve(BeatCount + 6);

    static const TCHAR* ShotZoneLabels[5] = {
        TEXT("STRAIGHT CAM"),
        TEXT("APEX CAM"),
        TEXT("EXIT CAM"),
        TEXT("AERIAL SWEEP"),
        TEXT("KERB CAM")
    };

    for (int32 B = 0; B < BeatCount; ++B)
    {
        const double StartM = double(B) * BeatLenM;
        const double EndM = StartM + BeatLenM;
        const double MidM = StartM + 0.5 * BeatLenM;

        // Inspect survey bends overlapping this beat to select authentic shot archetype & outside offset.
        bool bHasTightBend = false;
        bool bHasSBend = false;
        double DominantSign = (B % 2 == 0) ? 1.0 : -1.0;
        double BestBendStationM = MidM;
        double PrevSign = 0.0;
        double PrevBendM = -1000.0;

        for (const TourCircuit::FBendSpec& Bend : InSurvey.Bends)
        {
            const double BendMidM = 0.5 * (Bend.EntryCm + Bend.ExitCm) * 0.01;
            if (BendMidM >= StartM - 40.0 && BendMidM <= EndM + 40.0)
            {
                const double Sign = (Bend.SignedAngleRad >= 0.0) ? 1.0 : -1.0;
                if (PrevSign != 0.0 && Sign != PrevSign && FMath::Abs(BendMidM - PrevBendM) < 180.0)
                {
                    bHasSBend = true;
                }
                if (Bend.MinRadiusM > 1.0 && Bend.MinRadiusM < 90.0)
                {
                    bHasTightBend = true;
                    DominantSign = Sign;
                    BestBendStationM = BendMidM;
                }
                PrevSign = Sign;
                PrevBendM = BendMidM;
            }
        }

        ETourTvShotType Type = ETourTvShotType::FrontApproach;
        double AnchorM = EndM - 30.0;
        double HeightM = 5.5;
        float MinFov = 25.0f;
        float MaxFov = 46.0f;
        bool bBackup = false;

        if (bHasSBend)
        {
            Type = ETourTvShotType::ElevatedSweep;
            AnchorM = MidM;
            HeightM = 16.0;
            MinFov = 36.0f;
            MaxFov = 52.0f;
            bBackup = true;
        }
        else if (bHasTightBend)
        {
            Type = ETourTvShotType::ApexPan;
            AnchorM = BestBendStationM;
            HeightM = 4.5;
            MinFov = 30.0f;
            MaxFov = 46.0f;
        }
        else if (B % 3 == 0)
        {
            Type = ETourTvShotType::FrontApproach;
            AnchorM = EndM - 30.0;
            HeightM = 5.5;
            MinFov = 24.0f;
            MaxFov = 44.0f;
        }
        else if (B % 3 == 1)
        {
            Type = ETourTvShotType::RearReceding;
            AnchorM = StartM + 55.0;
            HeightM = 3.2;
            MinFov = 26.0f;
            MaxFov = 54.0f;
        }
        else
        {
            Type = ETourTvShotType::ElevatedSweep;
            AnchorM = MidM;
            HeightM = 15.0;
            MinFov = 36.0f;
            MaxFov = 52.0f;
            bBackup = true;
        }

        AnchorM = TourTvDirectorInternal::WrapStationM(AnchorM, LenM);
        const int32 SampleIdx = InSurvey.SampleIndex(AnchorM * 100.0);
        const double HalfW = InSurvey.Width(SampleIdx) * 0.01;
        const double OutSide = -DominantSign; // Outside of turn for ApexPan; alternates on straights
        const double WallM = InSurvey.Wall(SampleIdx, OutSide > 0.0 ? 1 : 0) * 0.01;
        const double SafeLatMag = FMath::Max(HalfW + 5.0, WallM - 1.5);
        double LatM = OutSide * FMath::Clamp(SafeLatMag, 12.5, 26.0);

        // Guard Suzuka-style 3D crossover underpass automatically.
        if (InSurvey.Crossover.bActive
            && AnchorM >= InSurvey.Crossover.UnderpassStartM - 30.0
            && AnchorM <= InSurvey.Crossover.UnderpassEndM + 30.0)
        {
            Type = ETourTvShotType::FrontApproach;
            AnchorM = TourTvDirectorInternal::WrapStationM(InSurvey.Crossover.UnderpassEndM + 35.0, LenM);
            HeightM = 2.8;
            LatM = FMath::Clamp(HalfW + 4.5, 11.0, 14.0);
            bBackup = false;
        }

        FTourTvCameraRig R;
        R.RigId = FName(*FString::Printf(TEXT("PROC_BEAT_%02d"), B + 1));
        R.HudZoneLabel = ShotZoneLabels[int32(Type)];
        R.ShotType = Type;
        R.EnterStationM = TourTvDirectorInternal::WrapStationM(StartM - OverlapM, LenM);
        R.ExitStationM = TourTvDirectorInternal::WrapStationM(EndM + OverlapM, LenM);
        R.PeakStationM = TourTvDirectorInternal::WrapStationM(MidM, LenM);
        R.AnchorStationM = AnchorM;
        R.LateralOffsetM = LatM;
        R.HeightAboveRoadM = HeightM;
        R.MinFovDeg = MinFov;
        R.MaxFovDeg = MaxFov;
        R.MaxRangeM = FMath::Max(260.0, BeatLenM + OverlapM + 95.0);
        R.PanDampingHz = (Type == ETourTvShotType::ElevatedSweep) ? 6.5f : 8.5f;
        R.TiltDampingHz = (Type == ETourTvShotType::ElevatedSweep) ? 6.0f : 7.5f;
        R.LeadTimeSec = 0.22;
        R.DriftVelMps = (Type == ETourTvShotType::ElevatedSweep) ? FVector(1.0, 0.0, 0.0) : FVector::ZeroVector;
        R.MaxDriftDistM = 6.0;
        R.PriorityWeight = 1.0f;
        R.bIsBackupSafe = bBackup;
        Out.Add(R);
    }

    // Ensure at least 4 high-visibility backup safe rigs exist.
    int32 BackupCount = 0;
    for (const FTourTvCameraRig& R : Out)
    {
        if (R.bIsBackupSafe) ++BackupCount;
    }
    if (BackupCount < 4)
    {
        Out.Append(GenerateBackupSafeRigs(InSurvey));
    }
    return Out;
}
