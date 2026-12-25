#include "TourRaceSession.h"
#include "Vehicle/TourVehicleRegistry.h"

namespace TourRace
{
namespace
{
    const TourMenu::FVehicleEntry& ResolveMenuVehicle(const FString& VehicleQuery, const TourMenu::FMenuState& FallbackMenu)
    {
        const TArray<TourMenu::FVehicleEntry>& List = TourMenu::Vehicles();
        if (!VehicleQuery.IsEmpty())
        {
            for (const auto& Entry : List)
            {
                if (Entry.Id.Equals(VehicleQuery, ESearchCase::IgnoreCase) ||
                    Entry.RegistryId.Equals(VehicleQuery, ESearchCase::IgnoreCase))
                    return Entry;
            }
            if (const TourVehicleRegistry::FVehicleEntry* Reg = TourVehicleRegistry::Find(VehicleQuery))
            {
                for (const auto& Entry : List)
                    if (Entry.RegistryId.Equals(Reg->Id, ESearchCase::IgnoreCase))
                        return Entry;
            }
        }
        return TourMenu::GetVehicle(FallbackMenu);
    }

    const TourMenu::FPaintVariant& ResolveMenuPaint(const TourMenu::FVehicleEntry& Vehicle, const FString& PaintQuery, int32 FallbackIndex)
    {
        if (!PaintQuery.IsEmpty())
        {
            for (const auto& Paint : Vehicle.Paints)
                if (Paint.Id.Equals(PaintQuery, ESearchCase::IgnoreCase))
                    return Paint;
        }
        return Vehicle.Paint(FallbackIndex);
    }

    int32 FindPaintIndex(const TourMenu::FVehicleEntry& Vehicle, const FString& PaintId)
    {
        for (int32 I = 0; I < Vehicle.Paints.Num(); ++I)
            if (Vehicle.Paints[I].Id.Equals(PaintId, ESearchCase::IgnoreCase))
                return I;
        return 0;
    }

    // Pick contrasting, visually distinct paint slots for multi-car grids.
    // For Huracan GT3 showcase: pair Blu Abissale (#27 Precision Pace) and Iron Dames #83 / Arancio Corsa (#83 Apex Hunter).
    int32 PickDistinctPaintIndex(const TourMenu::FVehicleEntry& Vehicle, int32 AiOrdinal, int32 AvoidIndex)
    {
        const int32 Count = Vehicle.Paints.Num();
        if (Count <= 1) return 0;

        if (Vehicle.Id.Equals(TEXT("huracan-gt3"), ESearchCase::IgnoreCase))
        {
            // Preferred visually high-contrast order for multi-car GT3 grids:
            // Iron Dames #83 (magenta), Blu Abissale (blue), Arancio Corsa (orange),
            // Giallo Volt (acid yellow), Verde Smeraldo (green), Alba Pearl (white), Titanio Satin (silver).
            static const TCHAR* PreferredOrder[] = {
                TEXT("abissale"), TEXT("iron-dames-83"), TEXT("corsa"),
                TEXT("volt"), TEXT("smeraldo"), TEXT("alba"), TEXT("titanio")
            };
            TArray<int32> Candidates;
            for (const TCHAR* Id : PreferredOrder)
            {
                const int32 Idx = FindPaintIndex(Vehicle, Id);
                if (Idx != AvoidIndex && !Candidates.Contains(Idx))
                    Candidates.Add(Idx);
            }
            if (!Candidates.IsEmpty())
                return Candidates[AiOrdinal % Candidates.Num()];
        }

        // General fallback for any vehicle (e.g. SU7 Ultra): step cleanly past AvoidIndex.
        int32 Idx = (AvoidIndex + 1 + AiOrdinal) % Count;
        if (Idx == AvoidIndex && Count > 1) Idx = (Idx + 1) % Count;
        return Idx;
    }

    struct FAiDriverPreset
    {
        const TCHAR* DisplayName;
        const TCHAR* ShortCode;
        TourDrive::EAIPersonality Personality;
    };

    // Showcase roster: P1 smooth exit-focused Precision Pace, P2 aggressive late-braker Apex Hunter,
    // followed by alternating archetypes up to 8 cars.
    const FAiDriverPreset& AiPreset(int32 AiOrdinal)
    {
        static constexpr FAiDriverPreset Presets[] = {
            {TEXT("#27 Precision Pace"), TEXT("PRC"), TourDrive::EAIPersonality::PrecisionPace},
            {TEXT("#83 Apex Hunter"),    TEXT("APX"), TourDrive::EAIPersonality::ApexHunter},
            {TEXT("#11 Apex Hunter II"), TEXT("AX2"), TourDrive::EAIPersonality::ApexHunter},
            {TEXT("#44 Precision II"),   TEXT("PR2"), TourDrive::EAIPersonality::PrecisionPace},
            {TEXT("#07 Balanced GT"),    TEXT("BAL"), TourDrive::EAIPersonality::Balanced},
            {TEXT("#99 Apex Charge"),    TEXT("AX3"), TourDrive::EAIPersonality::ApexHunter},
            {TEXT("#16 Smooth Line"),    TEXT("PR3"), TourDrive::EAIPersonality::PrecisionPace},
            {TEXT("#55 Club Pro"),       TEXT("PRO"), TourDrive::EAIPersonality::Balanced},
        };
        return Presets[TourMenu::WrapIndex(AiOrdinal, UE_ARRAY_COUNT(Presets))];
    }
}

const TCHAR* RacecraftStateName(ERacecraftState State)
{
    switch (State)
    {
    case ERacecraftState::Drafting:   return TEXT("DRAFT");
    case ERacecraftState::Overtaking: return TEXT("PASS");
    case ERacecraftState::Defending:  return TEXT("DEFEND");
    case ERacecraftState::SideBySide: return TEXT("SIDE");
    case ERacecraftState::Yielding:   return TEXT("YIELD");
    case ERacecraftState::FreeAir:
    default:                          return TEXT("CLEAR");
    }
}

TArray<FGridSlotSpec> BuildGrid(const TourMenu::FMenuState& MenuState, const FString& CliGridSpec)
{
    TArray<FGridSlotSpec> Slots;
    const TourMenu::FVehicleEntry& SelectedVehicle = TourMenu::GetVehicle(MenuState);
    const TourMenu::FPaintVariant& SelectedPaint = TourMenu::GetPaint(MenuState);
    const int32 SelectedPaintIdx = FindPaintIndex(SelectedVehicle, SelectedPaint.Id);

    // Optional explicit per-slot overrides: "Vehicle:Paint:Personality,..."
    TArray<FString> CustomTokens;
    if (!CliGridSpec.IsEmpty())
        CliGridSpec.ParseIntoArray(CustomTokens, TEXT(","), true);

    auto ApplyCustomToken = [&](FDriverIdentity& Id, int32 TokenIdx)
    {
        if (!CustomTokens.IsValidIndex(TokenIdx)) return;
        TArray<FString> Parts;
        CustomTokens[TokenIdx].TrimStartAndEnd().ParseIntoArray(Parts, TEXT(":"), false);
        const TourMenu::FVehicleEntry& Veh = ResolveMenuVehicle(Parts.Num() >= 1 ? Parts[0] : FString(), MenuState);
        Id.VehicleId = Veh.Id;
        if (Parts.Num() >= 2 && !Parts[1].IsEmpty())
        {
            const TourMenu::FPaintVariant& Paint = ResolveMenuPaint(Veh, Parts[1], 0);
            Id.PaintId = Paint.Id;
            Id.AccentColor = Paint.Color;
        }
        if (Parts.Num() >= 3 && !Parts[2].IsEmpty())
        {
            TourDrive::EAIPersonality Parsed = Id.Personality;
            if (TourDrive::ParsePersonality(Parts[2], Parsed))
                Id.Personality = Parsed;
        }
    };

    if (MenuState.RaceMode == TourMenu::ERaceMode::Solo)
    {
        FGridSlotSpec Slot;
        Slot.Identity.CarIndex = 0;
        Slot.Identity.GridSlot = 0;
        Slot.Identity.DisplayName = TEXT("Player");
        Slot.Identity.ShortCode = TEXT("PLY");
        Slot.Identity.Role = ECarRole::Human;
        Slot.Identity.Personality = TourDrive::EAIPersonality::Balanced;
        Slot.Identity.VehicleId = SelectedVehicle.Id;
        Slot.Identity.PaintId = SelectedPaint.Id;
        Slot.Identity.AccentColor = SelectedPaint.Color;
        Slot.StationOffsetM = 0.0;
        Slot.LateralOffsetM = 0.0;
        Slots.Add(MoveTemp(Slot));
        return Slots;
    }

    const int32 AiCount = TourMenu::EffectiveAICount(MenuState);
    if (MenuState.RaceMode == TourMenu::ERaceMode::Race)
    {
        // CarIndex 0 is always the possessed Human Player so FocusCarIndex=0 stays on the player.
        // Place the player on the final staggered grid slot (behind AI cars) so AI opponents
        // are immediately visible ahead at launch and pull away cleanly if the player pauses.
        FGridSlotSpec PlayerSlot;
        PlayerSlot.Identity.CarIndex = 0;
        PlayerSlot.Identity.GridSlot = AiCount;
        PlayerSlot.Identity.DisplayName = TEXT("Player");
        PlayerSlot.Identity.ShortCode = TEXT("PLY");
        PlayerSlot.Identity.Role = ECarRole::Human;
        PlayerSlot.Identity.Personality = TourDrive::EAIPersonality::Balanced;
        PlayerSlot.Identity.VehicleId = SelectedVehicle.Id;
        PlayerSlot.Identity.PaintId = SelectedPaint.Id;
        PlayerSlot.Identity.AccentColor = SelectedPaint.Color;
        PlayerSlot.StationOffsetM = -GridLongitudinalSpacingM * AiCount;
        PlayerSlot.LateralOffsetM = (AiCount % 2 == 0) ? -GridLateralStaggerM : GridLateralStaggerM;
        Slots.Add(MoveTemp(PlayerSlot));

        for (int32 I = 0; I < AiCount; ++I)
        {
            const FAiDriverPreset& Preset = AiPreset(I);
            const int32 PaintIdx = PickDistinctPaintIndex(SelectedVehicle, I, SelectedPaintIdx);
            const TourMenu::FPaintVariant& Paint = SelectedVehicle.Paint(PaintIdx);
            FGridSlotSpec Slot;
            Slot.Identity.CarIndex = I + 1;
            Slot.Identity.GridSlot = I;
            Slot.Identity.DisplayName = Preset.DisplayName;
            Slot.Identity.ShortCode = Preset.ShortCode;
            Slot.Identity.Role = ECarRole::AI;
            Slot.Identity.Personality = Preset.Personality;
            Slot.Identity.VehicleId = SelectedVehicle.Id;
            Slot.Identity.PaintId = Paint.Id;
            Slot.Identity.AccentColor = Paint.Color;
            ApplyCustomToken(Slot.Identity, I);
            Slot.StationOffsetM = -GridLongitudinalSpacingM * I;
            Slot.LateralOffsetM = (I % 2 == 0) ? -GridLateralStaggerM : GridLateralStaggerM;
            Slots.Add(MoveTemp(Slot));
        }
        return Slots;
    }

    // AI-Only Spectator Mode: 2..N AI cars racing on staggered grid slots.
    // Slot 0 (P1) = Precision Pace (smooth exit-focused); Slot 1 (P2, 8 m behind) = Apex Hunter
    // (late-braking aggressive diver) so they immediately hunt, draft, and battle into Abbey & Brooklands.
    const int32 TotalCars = FMath::Clamp(CustomTokens.Num() >= 2 ? CustomTokens.Num() : AiCount, 2, TourMenu::MaxGridCars);
    for (int32 I = 0; I < TotalCars; ++I)
    {
        const FAiDriverPreset& Preset = AiPreset(I);
        const int32 PaintIdx = PickDistinctPaintIndex(SelectedVehicle, I, INDEX_NONE);
        const TourMenu::FPaintVariant& Paint = SelectedVehicle.Paint(PaintIdx);
        FGridSlotSpec Slot;
        Slot.Identity.CarIndex = I;
        Slot.Identity.GridSlot = I;
        Slot.Identity.DisplayName = Preset.DisplayName;
        Slot.Identity.ShortCode = Preset.ShortCode;
        Slot.Identity.Role = ECarRole::AI;
        Slot.Identity.Personality = Preset.Personality;
        Slot.Identity.VehicleId = SelectedVehicle.Id;
        Slot.Identity.PaintId = Paint.Id;
        Slot.Identity.AccentColor = Paint.Color;
        ApplyCustomToken(Slot.Identity, I);
        Slot.StationOffsetM = -GridLongitudinalSpacingM * I;
        Slot.LateralOffsetM = (I % 2 == 0) ? -GridLateralStaggerM : GridLateralStaggerM;
        Slots.Add(MoveTemp(Slot));
    }
    return Slots;
}

FTransform ComputeGridTransform(const TourDrive::FRoute& Route, const FGridSlotSpec& Slot, double BaseZCm)
{
    const double StationCm = Slot.StationOffsetM * 100.;
    const double LateralCm = Slot.LateralOffsetM * 100.;
    if (Route.Length <= 0.)
        return FTransform(FRotator::ZeroRotator, FVector(StationCm, LateralCm, BaseZCm));

    if (Route.Survey.IsValid())
        return Route.Survey->TransformAtStationCm(StationCm, LateralCm, BaseZCm);

    const FVector2D Center2D = Route.At(StationCm);
    const FVector2D Ahead2D = Route.At(StationCm + 250.);
    const FVector2D Behind2D = Route.At(StationCm - 250.);
    const double CenterZ = Route.ElevationAt(StationCm);
    const double AheadZ = Route.ElevationAt(StationCm + 250.);
    const double BehindZ = Route.ElevationAt(StationCm - 250.);
    const FVector Fwd3D = FVector(Ahead2D.X - Behind2D.X, Ahead2D.Y - Behind2D.Y, AheadZ - BehindZ).GetSafeNormal();
    const FVector FlatRight = (FVector::UpVector ^ Fwd3D).GetSafeNormal();
    const FVector FlatUp = (Fwd3D ^ FlatRight).GetSafeNormal();
    const double Camber = Route.CamberAt(StationCm);
    FVector Right3D = FlatRight;
    FVector Up3D = FlatUp;
    if (FMath::Abs(Camber) >= 1.e-7)
    {
        const double C = FMath::Cos(Camber);
        const double S = FMath::Sin(Camber);
        Right3D = (FlatRight * C - FlatUp * S).GetSafeNormal();
        Up3D = (FlatUp * C + FlatRight * S).GetSafeNormal();
    }
    const FVector WorldPos = FVector(Center2D.X, Center2D.Y, CenterZ) + Right3D * LateralCm + Up3D * BaseZCm;
    const FRotator Facing = FRotationMatrix::MakeFromXZ(Fwd3D, Up3D).Rotator();
    return FTransform(Facing, WorldPos);
}

void ComputeStandings(const TArray<FCarTrackState>& States, const TArray<FDriverIdentity>& Identities,
    TArray<FCarStanding>& OutStandings, double TrackLengthM)
{
    OutStandings.Reset();
    const int32 N = States.Num();
    if (N <= 0) return;

    OutStandings.Reserve(N);
    for (int32 I = 0; I < N; ++I)
    {
        FCarStanding Entry;
        Entry.CarIndex = States[I].CarIndex;
        Entry.LapCount = States[I].LapCount;
        Entry.StationM = States[I].StationM;
        Entry.TotalProgressM = States[I].TotalProgressM;
        Entry.SpeedKph = States[I].SpeedMps * 3.6;
        Entry.bValid = States[I].bLapValid;
        Entry.bRecovering = States[I].bRecovering;
        Entry.RacecraftState = States[I].RacecraftState;
        if (Identities.IsValidIndex(I)) Entry.Identity = Identities[I];
        OutStandings.Add(MoveTemp(Entry));
    }

    OutStandings.Sort([](const FCarStanding& A, const FCarStanding& B)
    {
        if (!FMath::IsNearlyEqual(A.TotalProgressM, B.TotalProgressM, 1.e-4))
            return A.TotalProgressM > B.TotalProgressM;
        return A.Identity.GridSlot < B.Identity.GridSlot;
    });

    const double LeaderProgressM = OutStandings[0].TotalProgressM;
    const int32 LeaderLapCount = OutStandings[0].LapCount;
    const double LeaderSpeedMps = FMath::Max(15.0, OutStandings[0].SpeedKph / 3.6);
    for (int32 RankIdx = 0; RankIdx < OutStandings.Num(); ++RankIdx)
    {
        auto& Row = OutStandings[RankIdx];
        Row.Rank = RankIdx + 1;
        Row.GapToLeaderM = FMath::Max(0.0, LeaderProgressM - Row.TotalProgressM);
        Row.LapsBehind = (TrackLengthM > 1.0)
            ? FMath::Max(0, int32(FMath::FloorToDouble(Row.GapToLeaderM / TrackLengthM)))
            : FMath::Max(0, LeaderLapCount - Row.LapCount);
        const double RefSpeedMps = FMath::Max(15.0, 0.5 * (LeaderSpeedMps + Row.SpeedKph / 3.6));
        Row.GapToLeaderS = Row.GapToLeaderM / RefSpeedMps;
    }
}

double WrapStationDeltaM(double EgoStationM, double OtherStationM, double TrackLengthM)
{
    if (TrackLengthM <= 0.) return OtherStationM - EgoStationM;
    double Delta = FMath::Fmod(OtherStationM - EgoStationM, TrackLengthM);
    if (Delta >= TrackLengthM * 0.5) Delta -= TrackLengthM;
    else if (Delta < -TrackLengthM * 0.5) Delta += TrackLengthM;
    return Delta;
}

FRacecraftDecision EvaluateRacecraft(
    const FCarTrackState& Ego,
    const TArray<FCarTrackState>& AllCars,
    double TrackLengthM,
    double TrackHalfWidthM,
    double PlannedLineLateralM,
    double UpcomingSignedCurvatureInvM,
    const TourDrive::FAIPersonalityProfile& Personality,
    double Dt,
    FRacecraftMemory& InOutMemory)
{
    FRacecraftDecision Out;
    Out.State = ERacecraftState::FreeAir;
    Out.DriverInput.LateralOffsetM = 0.0;
    Out.DriverInput.BlendRateMps = 1.8;
    Out.DriverInput.LongitudinalSpeedCapMps = 0.0;
    Out.DriverInput.State = uint8(ERacecraftState::FreeAir);
    Out.DriverInput.bActive = false;

    const double SafeDt = FMath::Max(1.e-4, Dt);
    InOutMemory.HoldTimerS = FMath::Max(0.0, InOutMemory.HoldTimerS - SafeDt);

    // [Rationale] Maintain >= 0.85 m between chassis edge and asphalt edge and keep centerline
    // target <= 4.90 m during multi-car avoidance so transient cornering slip never crosses 6.0 m.
    constexpr double TrackEdgeSafetyM = 0.85;
    const double SafeHalfW = FMath::Max(1.0, FMath::Min(TrackHalfWidthM - Ego.HalfWidthM - TrackEdgeSafetyM, 4.90));
    // [Rationale] Longitudinal bumper overlap buffer for side-by-side "leave room" engagement (m).
    constexpr double SideBySideBufferM = 2.2;
    // [Rationale] Maximum lookahead distance to react to cars ahead (m).
    constexpr double AheadSenseRangeM = 58.0;
    // [Rationale] Maximum mirror distance to defend against a closing car behind (m).
    constexpr double RearSenseRangeM = 24.0;
    // [Rationale] Conservative kinematic deceleration budget for anti-rear-end following (m/s^2).
    constexpr double FollowBrakeDecelMps2 = 6.5;
    // [Rationale] Hard minimum inline bumper-to-bumper buffer (m) below which speed is capped below lead car.
    constexpr double HardBumperBufferM = 2.8;

    const FCarTrackState* ClosestSide = nullptr;
    double BestSideAbsDs = 1.e9;

    const FCarTrackState* ClosestAhead = nullptr;
    double BestAheadGapM = 1.e9;
    double BestAheadDs = 1.e9;

    const FCarTrackState* ClosestBehind = nullptr;
    double BestBehindGapM = 1.e9;

    for (const FCarTrackState& Other : AllCars)
    {
        if (Other.CarIndex == Ego.CarIndex) continue;
        const double Ds = WrapStationDeltaM(Ego.StationM, Other.StationM, TrackLengthM);
        const double CombinedHalfLen = Ego.HalfLengthM + Other.HalfLengthM;
        const double BumperGapM = FMath::Abs(Ds) - CombinedHalfLen;
        Out.NearestGapM = FMath::Min(Out.NearestGapM, FMath::Max(0.0, BumperGapM));

        const double AbsDnOther = FMath::Abs(Other.LateralM - Ego.LateralM);
        const bool bActualOverlap = FMath::Abs(Ds) <= CombinedHalfLen + 0.5;
        const bool bStaggeredClose = FMath::Abs(Ds) <= CombinedHalfLen + SideBySideBufferM
            && AbsDnOther >= (Ego.HalfWidthM + Other.HalfWidthM - 0.15);
        if (bActualOverlap || bStaggeredClose)
        {
            if (FMath::Abs(Ds) < BestSideAbsDs)
            {
                BestSideAbsDs = FMath::Abs(Ds);
                ClosestSide = &Other;
            }
        }
        else if (Ds > 0.0 && BumperGapM < AheadSenseRangeM)
        {
            if (BumperGapM < BestAheadGapM)
            {
                BestAheadGapM = BumperGapM;
                BestAheadDs = Ds;
                ClosestAhead = &Other;
            }
        }
        else if (Ds < 0.0 && BumperGapM < RearSenseRangeM)
        {
            if (BumperGapM < BestBehindGapM)
            {
                BestBehindGapM = BumperGapM;
                ClosestBehind = &Other;
            }
        }
    }

    auto FinalizeTargetTrackLateral = [&](double DesiredTrackLatM, double BlendRateMps, ERacecraftState State,
        double SpeedCapMps, int32 OpponentIdx, bool bSideBySide)
    {
        const double ClampedTrackLat = FMath::Clamp(DesiredTrackLatM, -SafeHalfW, SafeHalfW);
        const double LineOffsetM = ClampedTrackLat - PlannedLineLateralM;
        Out.State = State;
        Out.PrimaryOpponentIndex = OpponentIdx;
        Out.bSideBySide = bSideBySide;
        Out.DriverInput.LateralOffsetM = LineOffsetM;
        Out.DriverInput.BlendRateMps = BlendRateMps;
        Out.DriverInput.LongitudinalSpeedCapMps = SpeedCapMps;
        Out.DriverInput.State = uint8(State);
        Out.DriverInput.bActive = true;
        InOutMemory.LastDesiredOffsetM = LineOffsetM;
    };

    // 1. Highest priority: SIDE-BY-SIDE "LEAVE ROOM" rule.
    if (ClosestSide)
    {
        const double MinLatSpacingM = Ego.HalfWidthM + ClosestSide->HalfWidthM + Personality.SideBySideClearanceM;
        const bool bOtherOnLeft = (ClosestSide->LateralM < Ego.LateralM) ||
            (FMath::IsNearlyEqual(ClosestSide->LateralM, Ego.LateralM, 0.05) && Ego.CarIndex > ClosestSide->CarIndex);
        double DesiredTrackLat = PlannedLineLateralM;
        if (bOtherOnLeft)
            DesiredTrackLat = FMath::Max(PlannedLineLateralM, ClosestSide->LateralM + MinLatSpacingM);
        else
            DesiredTrackLat = FMath::Min(PlannedLineLateralM, ClosestSide->LateralM - MinLatSpacingM);

        // If a third car is also close ahead in our lane, still respect anti-rear-end cap.
        double SpeedCapMps = 0.0;
        if (ClosestAhead)
        {
            const double DnAhead = FMath::Abs(ClosestAhead->LateralM - Ego.LateralM);
            if (DnAhead < Ego.HalfWidthM + ClosestAhead->HalfWidthM + 0.65 && BestAheadGapM < 18.0)
            {
                const double SafeGap = FMath::Max(0.0, BestAheadGapM - HardBumperBufferM);
                SpeedCapMps = FMath::Sqrt(FMath::Max(0.0, ClosestAhead->SpeedMps * ClosestAhead->SpeedMps
                    + 2.0 * FollowBrakeDecelMps2 * SafeGap));
            }
        }
        FinalizeTargetTrackLateral(DesiredTrackLat, 4.2, ERacecraftState::SideBySide,
            SpeedCapMps, ClosestSide->CarIndex, true);
        return Out;
    }

    // 2. Second priority: CAR AHEAD — passing lane selection + safe longitudinal anti-rear-end guard.
    if (ClosestAhead)
    {
        const double Dn = ClosestAhead->LateralM - Ego.LateralM; // + = ahead car is to our right
        const double AbsDn = FMath::Abs(Dn);
        const double MinLatSpacingM = Ego.HalfWidthM + ClosestAhead->HalfWidthM + Personality.SideBySideClearanceM;
        const double InlineThresholdM = Ego.HalfWidthM + ClosestAhead->HalfWidthM + 0.80;
        const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
        const double DesiredFollowGapM = FMath::Max(Personality.MinFollowGapM, Ego.SpeedMps * Personality.FollowingGapTimeS);

        // Decide whether we want to attack/overtake or draft.
        const bool bCloseEnoughToAttack = (BestAheadGapM < FMath::Max(26.0, DesiredFollowGapM * 1.45))
            && (ClosingMps >= Personality.OvertakeCommitThresholdMps || BestAheadGapM < DesiredFollowGapM * 1.15);

        // Evaluate Left (-1) and Right (+1) passing lanes around the car ahead.
        const double LeftLaneLat = ClosestAhead->LateralM - MinLatSpacingM;
        const double RightLaneLat = ClosestAhead->LateralM + MinLatSpacingM;
        const bool bLeftOpen = LeftLaneLat >= -SafeHalfW;
        const bool bRightOpen = RightLaneLat <= SafeHalfW;

        int32 PassSign = 0;
        if (bCloseEnoughToAttack && (bLeftOpen || bRightOpen))
        {
            if (InOutMemory.HoldTimerS > 0.0 && InOutMemory.TargetCarIndex == ClosestAhead->CarIndex && InOutMemory.ChosenPassSign != 0)
            {
                const bool bHeldStillOpen = (InOutMemory.ChosenPassSign < 0) ? bLeftOpen : bRightOpen;
                if (bHeldStillOpen) PassSign = InOutMemory.ChosenPassSign;
            }
            if (PassSign == 0)
            {
                if (bLeftOpen && !bRightOpen) PassSign = -1;
                else if (bRightOpen && !bLeftOpen) PassSign = +1;
                else
                {
                    // Both lanes open: combine track margin, personality corner preference, and current side.
                    // UpcomingSignedCurvatureInvM > 0 -> right turn -> +1 (right) is INSIDE.
                    const double CornerSign = (FMath::Abs(UpcomingSignedCurvatureInvM) > 0.0018)
                        ? (UpcomingSignedCurvatureInvM > 0.0 ? 1.0 : -1.0) : 0.0;
                    const double LeftMargin = LeftLaneLat - (-SafeHalfW);
                    const double RightMargin = SafeHalfW - RightLaneLat;
                    // Personality inside-dive bias (+0.80 ApexHunter prefers inside, -0.60 PrecisionPace prefers outside).
                    const double RightInsideScore = CornerSign * Personality.InsideDiveBias * 2.2;
                    const double LeftInsideScore = -CornerSign * Personality.InsideDiveBias * 2.2;
                    // Mild natural preference for whichever side Ego is already slightly biased toward.
                    const double RightSideBonus = (Ego.LateralM > ClosestAhead->LateralM) ? 0.65 : 0.0;
                    const double LeftSideBonus = (Ego.LateralM < ClosestAhead->LateralM) ? 0.65 : 0.0;

                    const double ScoreLeft = LeftMargin * 0.65 + LeftInsideScore + LeftSideBonus;
                    const double ScoreRight = RightMargin * 0.65 + RightInsideScore + RightSideBonus;
                    PassSign = (ScoreRight >= ScoreLeft) ? +1 : -1;
                }
                InOutMemory.ChosenPassSign = PassSign;
                InOutMemory.TargetCarIndex = ClosestAhead->CarIndex;
                InOutMemory.HoldTimerS = 1.6;
            }
        }

        // Anti-rear-end longitudinal safety speed cap whenever Ego is still laterally overlapping Ahead.
        double SpeedCapMps = 0.0;
        const bool bStillInline = AbsDn < InlineThresholdM;
        if (bStillInline && BestAheadGapM < FMath::Max(32.0, DesiredFollowGapM * 1.8))
        {
            if (BestAheadGapM <= HardBumperBufferM)
            {
                // Emergency spacing restoration: stay safely behind lead bumper.
                SpeedCapMps = FMath::Max(4.0, ClosestAhead->SpeedMps - 2.2 * (HardBumperBufferM - BestAheadGapM) - 0.8);
            }
            else
            {
                const double KinematicCap = FMath::Sqrt(FMath::Max(0.0,
                    ClosestAhead->SpeedMps * ClosestAhead->SpeedMps
                    + 2.0 * FollowBrakeDecelMps2 * (BestAheadGapM - HardBumperBufferM)));
                if (PassSign == 0 || BestAheadGapM < DesiredFollowGapM * 0.85)
                {
                    // Smoothly match lead car speed inside following gap until lane clearance opens.
                    const double GapFrac = FMath::Clamp(
                        (BestAheadGapM - HardBumperBufferM) / FMath::Max(1.0, DesiredFollowGapM - HardBumperBufferM),
                        0.0, 1.0);
                    const double FollowTarget = ClosestAhead->SpeedMps + GapFrac * 4.5;
                    SpeedCapMps = FMath::Min(KinematicCap, FollowTarget);
                }
                else
                {
                    // Pulling out to pass, but still inline: obey kinematic braking guard only.
                    SpeedCapMps = KinematicCap;
                }
            }
        }

        if (PassSign != 0)
        {
            const double PassTrackLat = (PassSign > 0) ? RightLaneLat : LeftLaneLat;
            FinalizeTargetTrackLateral(PassTrackLat, 2.8, ERacecraftState::Overtaking,
                SpeedCapMps, ClosestAhead->CarIndex, false);
            return Out;
        }

        if (bStillInline && BestAheadGapM < DesiredFollowGapM * 1.5)
        {
            FinalizeTargetTrackLateral(PlannedLineLateralM, 2.0,
                SpeedCapMps > 0.0 ? ERacecraftState::Yielding : ERacecraftState::Drafting,
                SpeedCapMps, ClosestAhead->CarIndex, false);
            return Out;
        }
    }

    // 3. Third priority: CAR BEHIND CHALLENGING — disciplined defensive inside positioning.
    // Respects the "no late weave" rule: only shifts when gap >= 5.5 m and challenger is closing.
    if (ClosestBehind && BestBehindGapM >= 5.5 && BestBehindGapM < 22.0)
    {
        const double ChallengerClosingMps = ClosestBehind->SpeedMps - Ego.SpeedMps;
        if (ChallengerClosingMps > 0.5 && FMath::Abs(UpcomingSignedCurvatureInvM) > 0.0015)
        {
            const double CornerInsideSign = (UpcomingSignedCurvatureInvM > 0.0) ? 1.0 : -1.0;
            const double DefendShiftM = CornerInsideSign * (0.9 + Personality.DefenseAssertiveness * 1.4);
            const double TargetLat = FMath::Clamp(PlannedLineLateralM + DefendShiftM, -SafeHalfW, SafeHalfW);
            FinalizeTargetTrackLateral(TargetLat, 1.9, ERacecraftState::Defending,
                0.0, ClosestBehind->CarIndex, false);
            return Out;
        }
    }

    // 4. Free air: smoothly return onto optimal personality racing line.
    InOutMemory.ChosenPassSign = 0;
    InOutMemory.TargetCarIndex = INDEX_NONE;
    return Out;
}

void FCarTelemetryStats::Reset()
{
    *this = FCarTelemetryStats();
}

void FCarTelemetryStats::Record(double Dt, int32 LapIndex, double StationM, double SpeedKph,
    float Throttle, float Brake, float Steer,
    const TourDrive::FDriverTelemetry& DriverTel, ERacecraftState State)
{
    (void)Throttle;
    const double SafeDt = FMath::Max(1.e-4, Dt);
    ++Samples;
    PeakSpeedKph = FMath::Max(PeakSpeedKph, SpeedKph);
    MaxLateralOffsetAbsM = FMath::Max(MaxLateralOffsetAbsM, FMath::Abs(DriverTel.LateralOffsetM));
    BrakePedalSum += Brake;
    if (DriverTel.bTrailBraking)
    {
        ++TrailBrakeSamples;
        TrailBrakeShareSum += DriverTel.TrailBrakeShare;
    }
    if (DriverTel.bOffLineBrakeCompActive) ++OffLineCompSamples;
    if (State != ERacecraftState::FreeAir)
    {
        ++RacecraftActiveSamples;
        MaxRacecraftOffsetAbsM = FMath::Max(MaxRacecraftOffsetAbsM, FMath::Abs(DriverTel.LateralOffsetM));
        if (State == ERacecraftState::SideBySide) ++SideBySideSamples;
        else if (State == ERacecraftState::Overtaking) ++OvertakeSamples;
        else if (State == ERacecraftState::Defending) ++DefendSamples;
    }
    if (bHasPrevSteer)
    {
        const double Rate = (double(Steer) - PrevSteer) / SafeDt;
        SteerRateSqSum += Rate * Rate;
    }
    PrevSteer = Steer;
    bHasPrevSteer = true;

    // Capture heavy corner telemetry on flying lap 2 (or lap 1 if only 1 lap runs) so standing-start
    // transients don't skew Abbey braking comparison.
    const int32 TargetLap = (LapIndex >= 1) ? 1 : 0;
    if (TargetLap > BrakeZoneLap)
    {
        BrakeZoneLap = TargetLap;
        AbbeyBrakeStartM = -1.0;
        BrooklandsBrakeStartM = -1.0;
        StoweBrakeStartM = -1.0;
        BrooklandsMinKph = 999.0;
        StoweMinKph = 999.0;
        StoweExitKph = 0.0;
    }
    if (LapIndex == BrakeZoneLap)
    {
        // Abbey (T1) braking zone: 120..300 m
        if (AbbeyBrakeStartM < 0.0 && StationM >= 120.0 && StationM <= 300.0 && Brake > 0.15f)
            AbbeyBrakeStartM = StationM;
        // Brooklands (T6) heavy braking zone: 1550..2020 m
        if (BrooklandsBrakeStartM < 0.0 && StationM >= 1550.0 && StationM <= 2020.0 && Brake > 0.20f)
            BrooklandsBrakeStartM = StationM;
        if (StationM >= 1880.0 && StationM <= 2120.0)
            BrooklandsMinKph = FMath::Min(BrooklandsMinKph, SpeedKph);
        // Stowe (T15) heavy braking zone at end of Hangar Straight: 4620..5020 m
        if (StoweBrakeStartM < 0.0 && StationM >= 4620.0 && StationM <= 5020.0 && Brake > 0.20f)
            StoweBrakeStartM = StationM;
        if (StationM >= 4860.0 && StationM <= 5100.0)
            StoweMinKph = FMath::Min(StoweMinKph, SpeedKph);
        if (StationM >= 5100.0 && StationM <= 5175.0)
            StoweExitKph = FMath::Max(StoweExitKph, SpeedKph);
    }
}
}
