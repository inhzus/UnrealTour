#include "TourRaceSession.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "Vehicle/Physics/TourAero.h"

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

TArray<FGridSlotSpec> BuildGrid(const TourMenu::FMenuState& MenuState,
    const FString& CliGridSpec,
    const TourCircuit::FTourCircuitSurvey* Survey)
{
    TArray<FGridSlotSpec> Slots;
    const TourMenu::FVehicleEntry& SelectedVehicle = TourMenu::GetVehicle(MenuState);
    const TourMenu::FPaintVariant& SelectedPaint = TourMenu::GetPaint(MenuState);
    const int32 SelectedPaintIdx = FindPaintIndex(SelectedVehicle, SelectedPaint.Id);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> FallbackSurvey =
        TourTrackRegistry::GetSurvey(TourMenu::GetTrack(MenuState).CircuitId);
    const TourCircuit::FTourCircuitSurvey& ActiveSurvey = Survey ? *Survey : FallbackSurvey.Get();

    auto ResolveFrontNoseCm = [&](const FString& MenuVehicleId) -> double
    {
        const TourMenu::FVehicleEntry& MenuVeh = ResolveMenuVehicle(MenuVehicleId, MenuState);
        if (const TourVehicleRegistry::FVehicleEntry* Reg = TourVehicleRegistry::Find(MenuVeh.RegistryId))
            return Reg->ResolvedFrontNoseAheadCm();
        return 260.0;
    };

    auto PlaceInPaintedGridBox = [&](FGridSlotSpec& Slot)
    {
        const TourCircuit::FStartingGridBox Box = ActiveSurvey.GetStartingGridBox(Slot.Identity.GridSlot);
        const double NoseCm = ResolveFrontNoseCm(Slot.Identity.VehicleId);
        Slot.StationOffsetM = ActiveSurvey.ComputeGridSlotOriginStationCm(Slot.Identity.GridSlot, NoseCm) * 0.01;
        Slot.LateralOffsetM = Box.LateralOffsetCm * 0.01;
    };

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
        PlaceInPaintedGridBox(PlayerSlot);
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
            PlaceInPaintedGridBox(Slot);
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
        PlaceInPaintedGridBox(Slot);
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
    {
        const double CrownCm = Route.Survey->RoadCrownAtStationCm(StationCm, LateralCm);
        return Route.Survey->TransformAtStationCm(StationCm, LateralCm, BaseZCm + CrownCm);
    }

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

    if (Ego.bStartHold)
    {
        // During the 10 s standing-start hold, stay strictly neutral on grid boxes with zero
        // avoidance offsets, speed caps, or stale racecraft memory carried into lights-out.
        InOutMemory = {};
        return Out;
    }

    const double SafeDt = FMath::Max(1.e-4, Dt);
    InOutMemory.HoldTimerS = FMath::Max(0.0, InOutMemory.HoldTimerS - SafeDt);
    InOutMemory.DefendHoldTimerS = FMath::Max(0.0, InOutMemory.DefendHoldTimerS - SafeDt);

    // [Rationale] Maintain >= 1.35 m between chassis edge and asphalt edge and keep centerline
    // target <= 3.45 m during multi-car avoidance so cars stay strictly on asphalt (<6.0 m maxErr).
    constexpr double TrackEdgeSafetyM = 1.35;
    const double SafeHalfW = FMath::Max(1.0, FMath::Min(TrackHalfWidthM - Ego.HalfWidthM - TrackEdgeSafetyM, 3.45));
    // [Rationale] Longitudinal bumper overlap buffer for side-by-side "leave room" engagement (m).
    constexpr double SideBySideBufferM = 2.2;
    // [Rationale] Maximum lookahead distance to react to cars ahead (m).
    constexpr double AheadSenseRangeM = 58.0;
    // [Rationale] Maximum slipstream wake distance (m) & minimum activation speed (m/s).
    constexpr double DraftSenseRangeM = 48.0;
    constexpr double DraftMinSpeedMps = 15.0;
    // [Rationale] Maximum mirror distance to defend against a closing car behind (m).
    constexpr double RearSenseRangeM = 24.0;
    // [Rationale] Realistic GT3 kinematic braking budget for anti-rear-end following (m/s^2).
    // Uses 11.5 m/s^2 on straights, 8.2 m/s^2 when lead car brakes, and 5.5 m/s^2 inside corners
    // where friction-circle lateral load limits available longitudinal deceleration.
    constexpr double FollowBrakeDecelStraightMps2 = 11.5;
    constexpr double FollowBrakeDecelCornerMps2 = 7.2;
    constexpr double FollowBrakeDecelApexMps2 = 3.8;
    // [Rationale] Hard minimum inline bumper-to-bumper buffer (m) below which speed is capped below lead car.
    // [Tuned] Scales with speed (0.052 s allowance: 1.85 m minimum at slow hairpins, 2.95 m max in fast braking zones)
    // for zero rear-end collisions across 2-8 car packs while preserving tight G5 identical-car closure.
    const double HardBumperBufferM = FMath::Clamp(0.052 * Ego.SpeedMps, 1.85, (Ego.SpeedMps > 76.0) ? 3.85 : 2.95);
    // [Rationale] Standing-start launch corridor (m / s): cars hold staggered grid lanes off the line,
    // then blend smoothly onto the racing line before back-row Abbey braking (~136 m) so P7/P8 enter T1 settled.
    constexpr double LaunchHoldEndM = 45.0;
    constexpr double LaunchBlendEndM = 130.0;
    constexpr double LaunchMaxTimeS = 4.6;

    const TourAero::FAeroMap DraftMap = TourAero::FAeroMap::GT3Race();
    double ComputedAeroDraft = 0.0;

    const FCarTrackState* ClosestSide = nullptr;
    double BestSideAbsDs = 1.e9;
    const FCarTrackState* ClosestLeftSide = nullptr;
    double BestLeftSideAbsDn = 1.e9;
    const FCarTrackState* ClosestRightSide = nullptr;
    double BestRightSideAbsDn = 1.e9;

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

        const double DnSigned = Other.LateralM - Ego.LateralM;
        const double AbsDnOther = FMath::Abs(DnSigned);

        // Aerodynamic slipstream wake from any car ahead within DraftSenseRangeM (normalized [0, 1]).
        // Longitudinal decay uses TourAero::DraftStrengthAtGap; lateral overlap uses a smooth
        // expanding wake Gaussian so clean pull-outs shed tow naturally as Ego moves alongside.
        if (Ds > 0.0 && BumperGapM >= 0.0 && BumperGapM < DraftSenseRangeM && Ego.SpeedMps >= DraftMinSpeedMps)
        {
            const double WakeHalfW = Ego.HalfWidthM + Other.HalfWidthM + 0.035 * BumperGapM;
            if (AbsDnOther < WakeHalfW * 2.2)
            {
                const double LongWake = TourAero::DraftStrengthAtGap(BumperGapM, Ego.SpeedMps, DraftMap);
                const double LatRatio = AbsDnOther / FMath::Max(0.5, WakeHalfW);
                const double LatOverlap = FMath::Exp(-0.5 * LatRatio * LatRatio);
                ComputedAeroDraft = FMath::Max(ComputedAeroDraft, FMath::Clamp(LongWake * LatOverlap, 0.0, 1.0));
            }
        }
        // Door-to-door longitudinal overlap (|Ds| <= CombinedHalfLen - 0.60) is always SideBySide
        // so closely spaced parallel cars immediately separate laterally; in the bumper/staggered
        // zone (|Ds| > CombinedHalfLen - 0.60), require genuine lateral separation so a car
        // directly ahead nose-to-tail (AbsDn < 1.85 m) is NEVER misclassified as ClosestSide.
        const bool bActualOverlap = (FMath::Abs(Ds) <= CombinedHalfLen - 0.60);
        const bool bStaggeredClose = (FMath::Abs(Ds) <= CombinedHalfLen + SideBySideBufferM)
            && AbsDnOther >= (Ego.HalfWidthM + Other.HalfWidthM - 0.10);
        // Only exempt a car from longitudinal ClosestAhead tracking if it is genuinely beside us
        // (both longitudinally overlapped past the bumper zone AND laterally clear of our chassis).
        const bool bClearBesideForAhead = (FMath::Abs(Ds) <= CombinedHalfLen - 0.80)
            && (AbsDnOther >= Ego.HalfWidthM + Other.HalfWidthM - 0.05);
        if (bActualOverlap || bStaggeredClose)
        {
            if (FMath::Abs(Ds) < BestSideAbsDs)
            {
                BestSideAbsDs = FMath::Abs(Ds);
                ClosestSide = &Other;
            }
            if (DnSigned < 0.0 && AbsDnOther < BestLeftSideAbsDn)
            {
                BestLeftSideAbsDn = AbsDnOther;
                ClosestLeftSide = &Other;
            }
            else if (DnSigned >= 0.0 && AbsDnOther < BestRightSideAbsDn)
            {
                BestRightSideAbsDn = AbsDnOther;
                ClosestRightSide = &Other;
            }
        }
        // Always track cars ahead in longitudinal sensing (even if staggered/partially overlapping
        // near the rear corner) so anti-rear-end braking protection can never drop out.
        if (Ds > 0.0 && BumperGapM < AheadSenseRangeM && !bClearBesideForAhead)
        {
            if (BumperGapM < BestAheadGapM)
            {
                BestAheadGapM = BumperGapM;
                BestAheadDs = Ds;
                ClosestAhead = &Other;
            }
        }
        else if (Ds < 0.0 && BumperGapM < RearSenseRangeM && !bActualOverlap && !bStaggeredClose)
        {
            if (BumperGapM < BestBehindGapM)
            {
                BestBehindGapM = BumperGapM;
                ClosestBehind = &Other;
            }
        }
    }

    Out.AeroDraft = ComputedAeroDraft;
    Out.DriverInput.AeroDraft = ComputedAeroDraft;

    auto FinalizeTargetTrackLateral = [&](double DesiredTrackLatM, double BlendRateMps, ERacecraftState State,
        double SpeedCapMps, int32 OpponentIdx, bool bSideBySide,
        bool bHasLead = false, double LeadAccelMps2 = 0.0, double GapErrorM = 0.0)
    {
        // Longitudinal following must not pull the car off the already validated racing line.
        const double ClampedTrackLat = DesiredTrackLatM == PlannedLineLateralM
            ? PlannedLineLateralM : FMath::Clamp(DesiredTrackLatM, -SafeHalfW, SafeHalfW);
        const double LineOffsetM = ClampedTrackLat - PlannedLineLateralM;
        Out.State = State;
        Out.PrimaryOpponentIndex = OpponentIdx;
        Out.bSideBySide = bSideBySide;
        Out.AeroDraft = ComputedAeroDraft;
        Out.DriverInput.LateralOffsetM = LineOffsetM;
        Out.DriverInput.BlendRateMps = BlendRateMps;
        Out.DriverInput.LongitudinalSpeedCapMps = SpeedCapMps;
        Out.DriverInput.LeadAccelMps2 = LeadAccelMps2;
        Out.DriverInput.GapErrorM = GapErrorM;
        Out.DriverInput.AeroDraft = ComputedAeroDraft;
        Out.DriverInput.bHasLongitudinalLead = bHasLead;
        Out.DriverInput.State = uint8(State);
        Out.DriverInput.bActive = true;
        InOutMemory.LastDesiredOffsetM = LineOffsetM;
    };

    // 0. Standing-start Launch Corridor Phase:
    // Hold staggered grid lanes cleanly off the start line so P1 never swerves across P2,
    // and back-row grid cars (P7/P8 starting at -48..-56 m before the line) hold their staggered
    // lanes past start/finish and blend smoothly over 55..145 m right before Abbey T1 braking.
    const bool bNearStartGrid = (Ego.TotalProgressM < 260.0)
        && ((Ego.StationM > TrackLengthM * 0.85) || (Ego.StationM < 155.0));
    const double LaunchMetricM = bNearStartGrid
        ? ((Ego.StationM > TrackLengthM * 0.5) ? (Ego.StationM - TrackLengthM) : Ego.StationM)
        : Ego.TotalProgressM;
    const bool bInLaunchCorridor = !Ego.bStartHold && (Ego.LapCount == 0)
        && (Ego.RaceElapsedS >= 0.0) && (Ego.TotalProgressM < 260.0)
        && (Ego.RaceElapsedS < LaunchMaxTimeS || LaunchMetricM < LaunchBlendEndM)
        && (FMath::Abs(Ego.GridLateralOffsetM) > 0.25);
    // During the standing-start launch corridor, cars in staggered grid lanes (+/-2.2 m, 4.4 m apart)
    // must NOT break out into SideBySide early just because diagonal longitudinal gap shrinks below 6.8 m;
    // only yield to SideBySide if a neighbor is actually encroaching laterally (< 2.44 m center-to-center).
    const bool bLaunchLateralEncroach = ClosestSide
        && (FMath::Abs(ClosestSide->LateralM - Ego.LateralM) < (Ego.HalfWidthM + ClosestSide->HalfWidthM + 0.40));
    if (bInLaunchCorridor && !bLaunchLateralEncroach)
    {
        const double BlendAlpha = FMath::SmoothStep(LaunchHoldEndM, LaunchBlendEndM, LaunchMetricM);
        const double DesiredLat = FMath::Lerp(Ego.GridLateralOffsetM, PlannedLineLateralM, BlendAlpha);
        double SpeedCapMps = 0.0;
        bool bHasLead = false;
        double LeadAccel = 0.0;
        double GapErr = 0.0;
        int32 OppIdx = INDEX_NONE;
        if (ClosestAhead)
        {
            const double AbsDn = FMath::Abs(ClosestAhead->LateralM - Ego.LateralM);
            const bool bLeadBrakingLaunch = ClosestAhead->AccelMps2 < -1.2;
            const double InlineThresh = Ego.HalfWidthM + ClosestAhead->HalfWidthM + (bLeadBrakingLaunch ? 1.95 : 0.65);
            const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
            const double LaunchGuardM = bLeadBrakingLaunch ? 24.0 : 14.0;
            if (AbsDn < InlineThresh && (BestAheadGapM < HardBumperBufferM + 1.2 || bLeadBrakingLaunch || (ClosingMps > 0.4 && BestAheadGapM < LaunchGuardM))
                && BestAheadGapM < LaunchGuardM)
            {
                const double SafeGap = FMath::Max(0.0, BestAheadGapM - HardBumperBufferM);
                if (bLeadBrakingLaunch)
                {
                    const double AheadAcc = FMath::Clamp(ClosestAhead->AccelMps2, -16.0, 0.0);
                    const double ExcessDecel = FMath::Clamp(14.0 * (1.0 - 0.14 * ComputedAeroDraft) + AheadAcc, 1.4, 6.0);
                    SpeedCapMps = ClosestAhead->SpeedMps + FMath::Sqrt(2.0 * ExcessDecel * SafeGap);
                }
                else
                {
                    SpeedCapMps = FMath::Sqrt(FMath::Max(0.0, ClosestAhead->SpeedMps * ClosestAhead->SpeedMps
                        + 2.0 * FollowBrakeDecelStraightMps2 * SafeGap));
                }
                bHasLead = true;
                LeadAccel = ClosestAhead->AccelMps2;
                GapErr = BestAheadGapM - (HardBumperBufferM + 2.5);
                OppIdx = ClosestAhead->CarIndex;
            }
        }
        FinalizeTargetTrackLateral(DesiredLat, 3.4,
            SpeedCapMps > 0.0 ? ERacecraftState::Drafting : ERacecraftState::FreeAir,
            SpeedCapMps, OppIdx, false, bHasLead, LeadAccel, GapErr);
        // Launch-corridor grid lane is NOT an overtaking offset; never carry it into post-pass rejoin.
        InOutMemory.LastDesiredOffsetM = 0.0;
        return Out;
    }

    // 1. Highest priority: SIDE-BY-SIDE "LEAVE ROOM" rule (with bilateral 3-wide & track-edge squeeze arbitration).
    if (ClosestSide)
    {
        const double AbsUpcomingKSide = FMath::Abs(UpcomingSignedCurvatureInvM);
        const double CornerExtraClearM = (AbsUpcomingKSide > 0.014) ? 0.50
            : ((AbsUpcomingKSide > 0.0040) ? 0.30 : 0.0);
        const double MinLatSpacingM = Ego.HalfWidthM + ClosestSide->HalfWidthM + Personality.SideBySideClearanceM + CornerExtraClearM;
        double DesiredTrackLat = PlannedLineLateralM;
        double SqueezeYieldCapMps = 0.0;
        const double SideDs = WrapStationDeltaM(Ego.StationM, ClosestSide->StationM, TrackLengthM);
        const double AbsDnSide = FMath::Abs(ClosestSide->LateralM - Ego.LateralM);
        if (ClosestLeftSide && ClosestRightSide)
        {
            // Bilateral squeeze (3-wide): center cleanly in the corridor between both neighbors
            // and gently lift if the corridor is tight so cars never collide or get forced off-track.
            const double LeftEdge = ClosestLeftSide->LateralM + Ego.HalfWidthM + ClosestLeftSide->HalfWidthM;
            const double RightEdge = ClosestRightSide->LateralM - Ego.HalfWidthM - ClosestRightSide->HalfWidthM;
            DesiredTrackLat = 0.5 * (LeftEdge + RightEdge);
            if (RightEdge - LeftEdge < Personality.SideBySideClearanceM * 1.2)
            {
                SqueezeYieldCapMps = FMath::Max(6.0, FMath::Min(ClosestLeftSide->SpeedMps, ClosestRightSide->SpeedMps) - 1.8);
            }
        }
        else
        {
            const bool bOtherOnLeft = (ClosestSide->LateralM < Ego.LateralM) ||
                (FMath::IsNearlyEqual(ClosestSide->LateralM, Ego.LateralM, 0.05) && Ego.CarIndex > ClosestSide->CarIndex);
            if (bOtherOnLeft)
                DesiredTrackLat = FMath::Max(PlannedLineLateralM, ClosestSide->LateralM + MinLatSpacingM);
            else
                DesiredTrackLat = FMath::Min(PlannedLineLateralM, ClosestSide->LateralM - MinLatSpacingM);

            // Single-neighbor track-edge squeeze or slow-hairpin close-door wedge:
            // 1) If clamping DesiredTrackLat to SafeHalfW leaves insufficient lateral room beside ClosestSide;
            // 2) If already slow inside a tight hairpin/chicane (< 122 km/h, R < 67 m: Vale/Club/Luffield)
            //    and tightly door-to-door (< 0.70 m lateral clearance), the trailing car yields cleanly single-file;
            // 3) If trailing into a corner/braking zone with tight lateral margin.
            const double ClampedDesiredLat = FMath::Clamp(DesiredTrackLat, -SafeHalfW, SafeHalfW);
            const double AchievableLatClear = FMath::Abs(ClampedDesiredLat - ClosestSide->LateralM);
            const bool bTrackEdgePinch = AchievableLatClear < (Ego.HalfWidthM + ClosestSide->HalfWidthM + 0.35);
            const bool bSlowHairpinDoorWedge = (Ego.SpeedMps < 34.0) && (AbsUpcomingKSide > 0.015)
                && (AbsDnSide < Ego.HalfWidthM + ClosestSide->HalfWidthM + 0.70)
                && (SideDs > 0.20 || (FMath::Abs(SideDs) <= 0.20 && Ego.CarIndex > ClosestSide->CarIndex));
            const bool bCornerWedgeTrailing = (SideDs > 0.25)
                && (AbsUpcomingKSide > 0.0055 || ClosestSide->AccelMps2 < -1.2)
                && (FMath::Abs(DesiredTrackLat) > SafeHalfW - 0.15 || AbsDnSide < MinLatSpacingM - 0.20);
            if ((bTrackEdgePinch && SideDs > -0.60) || bSlowHairpinDoorWedge || bCornerWedgeTrailing)
            {
                const double YieldMarginMps = (bTrackEdgePinch || bSlowHairpinDoorWedge) ? 2.6 : 2.0;
                SqueezeYieldCapMps = FMath::Max(5.0, ClosestSide->SpeedMps - YieldMarginMps);
            }
        }

        // If a car ahead (including a staggered ClosestSide braking into a corner) is close in our lane,
        // apply exact relative deceleration anti-rear-end kinematics so converging lines never tap.
        double SpeedCapMps = SqueezeYieldCapMps;
        bool bHasLead = (SqueezeYieldCapMps > 0.0 && SideDs > 0.0);
        double LeadAccel = bHasLead ? ClosestSide->AccelMps2 : 0.0;
        double GapErr = bHasLead ? -1.5 : 0.0;
        if (ClosestAhead)
        {
            const double DnAhead = FMath::Abs(ClosestAhead->LateralM - Ego.LateralM);
            const bool bLeadBrakingSide = ClosestAhead->AccelMps2 < -1.0;
            const double SideAheadInlineM = Ego.HalfWidthM + ClosestAhead->HalfWidthM
                + ((bLeadBrakingSide || AbsUpcomingKSide > 0.0045) ? 1.50 : 0.70);
            if (DnAhead < SideAheadInlineM && BestAheadGapM < 24.0)
            {
                double AheadCap = 0.0;
                if (BestAheadGapM <= HardBumperBufferM)
                {
                    AheadCap = FMath::Max(4.0, ClosestAhead->SpeedMps - 2.6 * (HardBumperBufferM - BestAheadGapM) - 0.8);
                }
                else if (bLeadBrakingSide)
                {
                    const double DirtyAirScale = 1.0 - 0.14 * ComputedAeroDraft;
                    const double AheadAcc = FMath::Clamp(ClosestAhead->AccelMps2, -16.0, 0.0);
                    const double EgoMaxBrake = ((AbsUpcomingKSide > 0.005) ? 11.5 : 15.6) * DirtyAirScale;
                    const double MinFloor = FMath::Lerp(0.18, 1.05, FMath::Clamp((BestAheadGapM - 5.5) / 6.5, 0.0, 1.0));
                    const double ExcessDecel = FMath::Clamp(EgoMaxBrake + AheadAcc, MinFloor, 5.5);
                    const double SafeGap = FMath::Max(0.0, BestAheadGapM - HardBumperBufferM);
                    AheadCap = ClosestAhead->SpeedMps + FMath::Sqrt(2.0 * ExcessDecel * SafeGap);
                }
                else
                {
                    const double SafeGap = FMath::Max(0.0, BestAheadGapM - HardBumperBufferM);
                    AheadCap = FMath::Sqrt(FMath::Max(0.0, ClosestAhead->SpeedMps * ClosestAhead->SpeedMps
                        + 2.0 * FollowBrakeDecelStraightMps2 * SafeGap));
                }
                SpeedCapMps = (SpeedCapMps > 0.0) ? FMath::Min(SpeedCapMps, AheadCap) : AheadCap;
                bHasLead = true;
                LeadAccel = ClosestAhead->AccelMps2;
                GapErr = BestAheadGapM - (HardBumperBufferM + 2.5);
            }
        }
        FinalizeTargetTrackLateral(DesiredTrackLat, 4.2, ERacecraftState::SideBySide,
            SpeedCapMps, ClosestSide->CarIndex, true, bHasLead, LeadAccel, GapErr);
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

        // Decide whether we have genuine closing pace to commit to an overtaking lane change,
        // or should stay smoothly on the optimal racing line drafting behind the lead car.
        // Phase-compensated closing speed compares both cars at the SAME spatial station:
        // dV_true = (V_ego - V_ahead) + a_ahead * (ds / V_ego). Eliminates braking-zone
        // accordion false positives where identical cars 8 m apart appear to close by +3 m/s
        // simply because the lead car reached the brake marker 0.15 s earlier.
        const double AbsUpcomingK = FMath::Abs(UpcomingSignedCurvatureInvM);
        const bool bOnStraight = AbsUpcomingK < 0.0040;
        const bool bTightHairpin = AbsUpcomingK > 0.017;
        // Track-agnostic high-speed sweeper / S-chicane & mid-corner apex guards:
        //  - bHighSpeedSweeper: do not initiate marginal dives into >150 km/h, >0.95g sweepers (Maggotts, Eau Rouge);
        //  - bInMidCorner: once already slowed inside a medium/slow bend (<173 km/h, |k| > 0.0075, e.g. Luffield/Becketts/Club),
        //    do not launch a brand-new dive into a lead car's V-line apex (high-speed Stowe approaches >= 48 m/s stay allowed).
        const double HighSpeedCornerLatG = (Ego.SpeedMps * Ego.SpeedMps * AbsUpcomingK) / 9.81;
        const bool bHighSpeedSweeper = (Ego.SpeedMps > 42.0 && HighSpeedCornerLatG > 0.95
            && AbsUpcomingK < 0.012 && ClosingMps < 3.5);
        const bool bInMidCorner = (Ego.SpeedMps < 48.0 && AbsUpcomingK > 0.0075);
        const double PhaseLeadS = FMath::Clamp(BestAheadDs / FMath::Max(Ego.SpeedMps, 12.0), 0.0, 0.45);
        const double AheadAccelClamped = FMath::Clamp(ClosestAhead->AccelMps2, -16.0, 10.0);
        const double TrueClosingMps = ClosingMps + AheadAccelClamped * PhaseLeadS;
        const bool bAheadBraking = AheadAccelClamped < -1.2;
        if (bHighSpeedSweeper || bInMidCorner || bAheadBraking)
        {
            InOutMemory.HoldTimerS = 0.0;
        }
        // [Tuned] Slipstream-aware overtaking commit:
        //  1) Strong pure pace advantage (ClosingMps > 2.2) into any non-hairpin, non-sweeper, non-mid-corner bend;
        //  2) Slipstream tow attack (AeroDraft >= 0.22) on true straights (AbsUpcomingK < 0.0030)
        //     when genuinely closing > 1.35 m/s (lets towed cars pull out cleanly when they have a real run,
        //     avoiding premature off-line lingering on Lap 1);
        //  3) Close straight-line run (< 10.0 m) with > 1.05 m/s true closing speed.
        const bool bHasClosingPace = !bTightHairpin && !bHighSpeedSweeper && !bInMidCorner && !bAheadBraking
            && ClosingMps > 2.2 && Ego.AccelMps2 > -1.2 && TrueClosingMps > Personality.OvertakeCommitThresholdMps;
        const bool bSlipstreamAttack = (AbsUpcomingK < 0.0030) && !bHighSpeedSweeper && !bInMidCorner && !bAheadBraking
            && ComputedAeroDraft >= 0.22 && BestAheadGapM < 18.0
            && ClosingMps > 1.35 && Ego.AccelMps2 > -0.8
            && TrueClosingMps > FMath::Max(1.05, Personality.OvertakeCommitThresholdMps);
        const double StraightAttackThreshMps = FMath::Max(1.05, Personality.OvertakeCommitThresholdMps + 0.15);
        const bool bStraightCloseAttack = bOnStraight && !bHighSpeedSweeper && !bInMidCorner && !bAheadBraking
            && BestAheadGapM < 10.0 && ClosingMps > StraightAttackThreshMps
            && Ego.AccelMps2 > -0.8 && TrueClosingMps > StraightAttackThreshMps;
        const bool bCloseEnoughToAttack = (BestAheadGapM < FMath::Max(22.0, DesiredFollowGapM * 1.45))
            && (bHasClosingPace || bSlipstreamAttack || bStraightCloseAttack);

        // Evaluate Left (-1) and Right (+1) passing lanes around the car ahead,
        // verifying that no third car occupies the target lane in dense 4-8 car packs.
        const double LeftLaneLat = ClosestAhead->LateralM - MinLatSpacingM;
        const double RightLaneLat = ClosestAhead->LateralM + MinLatSpacingM;
        auto IsLaneClearOfThirdCars = [&](double CandidateLatM) -> bool
        {
            for (const FCarTrackState& Third : AllCars)
            {
                if (Third.CarIndex == Ego.CarIndex || Third.CarIndex == ClosestAhead->CarIndex) continue;
                const double Ds3 = WrapStationDeltaM(Ego.StationM, Third.StationM, TrackLengthM);
                if (Ds3 > -(Ego.HalfLengthM + Third.HalfLengthM + 2.5) && Ds3 < BestAheadDs + 10.0)
                {
                    if (FMath::Abs(Third.LateralM - CandidateLatM) < (Ego.HalfWidthM + Third.HalfWidthM + 0.75))
                        return false;
                }
            }
            return true;
        };
        const bool bLeftOpen = (LeftLaneLat >= -SafeHalfW) && IsLaneClearOfThirdCars(LeftLaneLat);
        const bool bRightOpen = (RightLaneLat <= SafeHalfW) && IsLaneClearOfThirdCars(RightLaneLat);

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

        // Anti-rear-end longitudinal safety speed cap whenever Ego is laterally overlapping Ahead,
        // widened during corner entry / braking so converging early-apex vs late-apex lines never collide at the apex.
        // Never drop the guard during lane-change initiation before clear lateral spacing is actually established.
        double SpeedCapMps = 0.0;
        const double CornerConvergeMarginM = (bAheadBraking || AbsUpcomingK > 0.0045) ? 1.95 : 0.80;
        const double EffectiveInlineM = Ego.HalfWidthM + ClosestAhead->HalfWidthM + CornerConvergeMarginM;
        const bool bClearlyAlongsideOrClearLane = (PassSign != 0)
            && (AbsDn >= MinLatSpacingM - 0.10) && !bAheadBraking && (AbsUpcomingK < 0.0045);
        // When a car ahead is already slamming >1.0g brakes for a corner (e.g. Kemmel -> Les Combes)
        // and Ego is not executing a pass (PassSign == 0), both cars' lines converge to the same
        // corner braking/apex corridor even if they started on opposite sides of a wide straight
        // before Ego's own 125 m curvature preview reaches the corner.
        const bool bConvergingLaterally = bAheadBraking && (PassSign == 0)
            && (AheadAccelClamped < -10.0) && (AbsDn < 7.5) && (BestAheadGapM < 38.0)
            && (Ego.SpeedMps > 65.0 || AbsUpcomingK > 0.0065);
        const bool bStillInline = !bClearlyAlongsideOrClearLane
            && (bConvergingLaterally
                || AbsDn < ((PassSign == 0 || bAheadBraking || AbsUpcomingK >= 0.0045) ? EffectiveInlineM : InlineThresholdM));
        const double GapErr = BestAheadGapM - DesiredFollowGapM;
        // Account for live AeroDraft dirty-air downforce loss (-14% max) and +5-6.5 km/h slipstream closing speed
        // so trailing cars react slightly earlier into Brooklands/Maggotts/Vale braking zones with zero rear-end taps.
        const double DirtyAirBrakeScale = 1.0 - 0.14 * ComputedAeroDraft;
        const bool bUltraHighSpeedDraftBrake = bAheadBraking && AheadAccelClamped < -8.0
            && Ego.SpeedMps > 75.5 && ComputedAeroDraft >= 0.25;
        const bool bSustainedDirtyAirBrake = bAheadBraking && AheadAccelClamped < -10.5
            && ComputedAeroDraft >= 0.45 && BestAheadGapM < 14.0 && ClosingMps > 0.85;
        const bool bHeavySlipstreamClose = bUltraHighSpeedDraftBrake || bSustainedDirtyAirBrake
            || (bAheadBraking && AheadAccelClamped < -9.5 && ComputedAeroDraft >= 0.55 && ClosingMps > 1.8);
        const double DraftExtraRangeM = bHeavySlipstreamClose
            ? (10.0 * FMath::Max(ComputedAeroDraft, 0.55))
            : ((bAheadBraking && ComputedAeroDraft >= 0.25 && ClosingMps > 1.5) ? (4.0 * ComputedAeroDraft) : 0.0);
        const double MaxInlineRangeM = (Ego.SpeedMps > 74.0) ? 62.0 : 48.0;
        const double InlineGuardRangeM = bAheadBraking
            ? (FMath::Clamp(0.62 * Ego.SpeedMps, 26.0, MaxInlineRangeM) + DraftExtraRangeM)
            : 18.0;
        if (bStillInline && BestAheadGapM < InlineGuardRangeM)
        {
            if (BestAheadGapM <= HardBumperBufferM)
            {
                // Emergency spacing restoration: stay safely behind lead bumper.
                SpeedCapMps = FMath::Max(4.0, ClosestAhead->SpeedMps - 2.6 * (HardBumperBufferM - BestAheadGapM) - 0.8);
            }
            else
            {
                // Only treat braking as safely matched if Ego is both decelerating at least as hard
                // as Ahead AND no longer closing in speed (otherwise a late-braker keeps closing into
                // an early-braker's bumper through Village/Vale turn-in).
                const bool bMatchedBraking = bAheadBraking
                    && (Ego.AccelMps2 <= AheadAccelClamped + 1.2)
                    && (ClosingMps <= 0.4);
                const bool bCornerClosing = (AbsUpcomingK > 0.0042) && (ClosingMps > 0.45);
                const double BaseDecelMps2 = bCornerClosing
                    ? FollowBrakeDecelApexMps2
                    : ((bAheadBraking || AbsUpcomingK > 0.005) ? FollowBrakeDecelCornerMps2 : FollowBrakeDecelStraightMps2);
                const double EffDecelMps2 = BaseDecelMps2 * DirtyAirBrakeScale;
                // Reserve brake-onset reaction distance when the lead car is braking harder than Ego,
                // carrying higher apex speed, or approaching at slipstream tow speed in dirty air.
                const double BrakeDeltaMps2 = FMath::Max(0.0, Ego.AccelMps2 - AheadAccelClamped);
                const double DraftReactGain = bHeavySlipstreamClose ? 0.38 : 0.18;
                const double DraftReactM = (ComputedAeroDraft >= 0.12)
                    ? (DraftReactGain * ComputedAeroDraft * FMath::Max(0.0, ClosingMps)) : 0.0;
                const double HeavyDraftBufferM = (bHeavySlipstreamClose && ClosingMps > 2.2) ? 1.0 : 0.0;
                const double ReactionDistM = ((bAheadBraking && !bMatchedBraking)
                    ? (0.34 * FMath::Max(0.0, ClosingMps) + 0.065 * BrakeDeltaMps2)
                    : (bCornerClosing ? (0.35 * ClosingMps) : 0.0)) + DraftReactM + HeavyDraftBufferM;
                const double SafeGapM = FMath::Max(0.0, BestAheadGapM - HardBumperBufferM - ReactionDistM);
                // When the lead car is already braking hard, Ego only has EXCESS braking authority
                // (a_excess = a_max_ego - |a_lead|) to close speed difference, so use exact relative
                // kinematics v_cap = v_lead + sqrt(2 * a_excess * SafeGap) instead of assuming v_lead
                // stays constant (whose sqrt(v^2 + 2*a*d) - v margin balloons as 1/v in slow corners).
                double KinematicCap = 0.0;
                if (bAheadBraking)
                {
                    // Under heavy dirty-air slipstream closing (e.g. +5 km/h tow into Vale/Brooklands),
                    // Ego's -14% downforce loss leaves weaker peak braking than the clean-air leader, so keep
                    // MinExcessFloor low (0.12 m/s^2) up to 20 m; inside slow tight hairpins (V < 36 m/s, |K| > 0.015)
                    // and high-G dirty-air sweepers (Maggotts: V < 46 m/s, |K| > 0.0095, draft >= 0.60),
                    // friction-circle lateral load limits turn-in braking to ~8.2-8.8 m/s^2.
                    const double StraightMaxBrakeMps2 = (Ego.SpeedMps > 74.0) ? 13.5 : 15.6;
                    const bool bTightChicaneDraft = (Ego.SpeedMps < 52.0 && AbsUpcomingK > 0.014 && ComputedAeroDraft >= 0.30);
                    const double BaseMaxBrakeMps2 = bTightChicaneDraft ? 7.6
                        : ((Ego.SpeedMps < 46.0 && AbsUpcomingK > 0.015) ? 8.0
                            : ((Ego.SpeedMps < 46.0 && AbsUpcomingK > 0.0095 && ComputedAeroDraft >= 0.60) ? 8.8
                                : ((AbsUpcomingK > 0.005) ? 11.5 : StraightMaxBrakeMps2)));
                    const double EgoMaxBrakeMps2 = BaseMaxBrakeMps2 * DirtyAirBrakeScale;
                    const double MinExcessFloor = (bHeavySlipstreamClose || bTightChicaneDraft)
                        ? 0.12
                        : FMath::Lerp(0.18, 1.05, FMath::Clamp((BestAheadGapM - 5.5) / 6.5, 0.0, 1.0));
                    const double ExcessBrakeMps2 = FMath::Clamp(EgoMaxBrakeMps2 + AheadAccelClamped, MinExcessFloor, 5.5);
                    KinematicCap = ClosestAhead->SpeedMps + FMath::Sqrt(2.0 * ExcessBrakeMps2 * SafeGapM);
                }
                else
                {
                    KinematicCap = FMath::Sqrt(FMath::Max(0.0,
                        ClosestAhead->SpeedMps * ClosestAhead->SpeedMps
                        + 2.0 * EffDecelMps2 * SafeGapM));
                }
                // Project closure over reaction horizon (including differential decel when lead brakes first).
                constexpr double ReactionHorizonS = 0.55;
                const double PredictedGapM = BestAheadGapM
                    - ReactionHorizonS * FMath::Max(0., ClosingMps)
                    - 0.5 * ReactionHorizonS * ReactionHorizonS * (bAheadBraking ? BrakeDeltaMps2 : 0.0);
                if ((!bMatchedBraking || PredictedGapM < HardBumperBufferM + 0.80) && Ego.SpeedMps > KinematicCap)
                {
                    SpeedCapMps = KinematicCap;
                }
                else if ((bAheadBraking && !bMatchedBraking && PredictedGapM < HardBumperBufferM + 0.60)
                    || (bCornerClosing && PredictedGapM < HardBumperBufferM + 0.60))
                {
                    // Match lead speed cleanly when closing gently (preserves tight G5 Vale/Club gap),
                    // shedding extra margin only under rapid closing (> 0.8 m/s).
                    const double ExtraYieldMps = FMath::Clamp((ClosingMps - 0.8) * 0.25, 0.0, 0.45);
                    SpeedCapMps = FMath::Min(KinematicCap, FMath::Max(4.0, ClosestAhead->SpeedMps - ExtraYieldMps));
                }
            }
        }

        if (PassSign != 0)
        {
            // Cap lateral step relative to planned line inside corners so overtaking cars never whip
            // wide across the track and exceed asphalt edge bounds on corner exit.
            const double RawPassLat = (PassSign > 0) ? RightLaneLat : LeftLaneLat;
            const double MaxCornerSwingM = (AbsUpcomingK > 0.0040) ? 2.6 : 4.2;
            const double PassTrackLat = PlannedLineLateralM
                + FMath::Clamp(RawPassLat - PlannedLineLateralM, -MaxCornerSwingM, MaxCornerSwingM);
            FinalizeTargetTrackLateral(PassTrackLat, 2.6, ERacecraftState::Overtaking,
                SpeedCapMps, ClosestAhead->CarIndex, false, SpeedCapMps > 0.0, ClosestAhead->AccelMps2, GapErr);
            return Out;
        }

        if (bStillInline && (SpeedCapMps > 0.0 || BestAheadGapM < DesiredFollowGapM * 1.4))
        {
            // FIA "no moving under braking" rejoin discipline: if we were off-line attempting a pass
            // and a closely following car is within 12 m behind on the racing line while braking,
            // hold our current lane smoothly instead of chopping across its nose.
            double FollowTargetLat = PlannedLineLateralM;
            double FollowBlendRate = 2.0;
            if (ClosestBehind && BestBehindGapM < 12.0
                && (Ego.AccelMps2 < -2.5 || bAheadBraking)
                && FMath::Abs(InOutMemory.LastDesiredOffsetM) > 0.35)
            {
                const bool bMovingTowardBehind =
                    (PlannedLineLateralM - Ego.LateralM) * (ClosestBehind->LateralM - Ego.LateralM) > 0.0;
                if (bMovingTowardBehind)
                {
                    FollowTargetLat = FMath::Clamp(Ego.LateralM, -SafeHalfW, SafeHalfW);
                    FollowBlendRate = 0.8;
                }
            }
            FinalizeTargetTrackLateral(FollowTargetLat, FollowBlendRate,
                SpeedCapMps > 0.0 ? ERacecraftState::Yielding : ERacecraftState::Drafting,
                SpeedCapMps, ClosestAhead->CarIndex, false, SpeedCapMps > 0.0, ClosestAhead->AccelMps2, GapErr);
            return Out;
        }
    }

    // 3. Third priority: SAFE REJOIN GUARD strictly after completing an overtake on ClosestBehind,
    // followed by disciplined defensive inside positioning without sudden swerves or phantom braking.
    const bool bJustPassedBehind = ClosestBehind
        && (BestBehindGapM < 4.0)
        && (InOutMemory.HoldTimerS > 0.0)
        && (InOutMemory.ChosenPassSign != 0)
        && (InOutMemory.TargetCarIndex == ClosestBehind->CarIndex);
    if (bJustPassedBehind)
    {
        const double RejoinClearM = Ego.HalfWidthM + ClosestBehind->HalfWidthM + Personality.SideBySideClearanceM;
        const double DnBehind = FMath::Abs(ClosestBehind->LateralM - Ego.LateralM);
        if (FMath::Abs(InOutMemory.LastDesiredOffsetM) > 0.35 && DnBehind < RejoinClearM + 0.8)
        {
            // Hold our passing lane gently until the passed car is safely behind our rear bumper (>= 4.0 m)
            // instead of chopping back across its front splitter.
            const double HoldTrackLat = FMath::Clamp(PlannedLineLateralM + InOutMemory.LastDesiredOffsetM, -SafeHalfW, SafeHalfW);
            FinalizeTargetTrackLateral(HoldTrackLat, 1.2, ERacecraftState::Overtaking,
                0.0, ClosestBehind->CarIndex, false);
            return Out;
        }
    }

    // Disciplined defensive inside positioning: ONLY on straight fast approach well before braking
    // (BestBehindGapM >= 11.0 m, Ego not braking, AbsUpK < 0.0045, and no slowing car closely ahead) —
    // immediately releases once braking begins or challenger closes < 9.0 m so we never move across a late-braker's nose.
    const bool bBlockedAheadForDefend = ClosestAhead && (BestAheadGapM < 28.0)
        && (ClosestAhead->AccelMps2 < -0.5 || Ego.SpeedMps > ClosestAhead->SpeedMps + 1.0);
    if (Ego.AccelMps2 < -0.8 || !ClosestBehind || BestBehindGapM < 9.0 || bBlockedAheadForDefend
        || FMath::Abs(UpcomingSignedCurvatureInvM) > 0.0045)
        InOutMemory.DefendHoldTimerS = 0.0;

    if (ClosestBehind && BestBehindGapM >= 11.0 && BestBehindGapM < 24.0 && Ego.AccelMps2 > -0.3 && !bBlockedAheadForDefend)
    {
        const double BehindDs = BestBehindGapM + Ego.HalfLengthM + ClosestBehind->HalfLengthM;
        const double BehindPhaseS = FMath::Clamp(BehindDs / FMath::Max(ClosestBehind->SpeedMps, 12.0), 0.0, 0.45);
        const double EgoAccelClamped = FMath::Clamp(Ego.AccelMps2, -16.0, 10.0);
        const double TrueChallengerClosingMps = (ClosestBehind->SpeedMps - Ego.SpeedMps) + EgoAccelClamped * BehindPhaseS;
        const double AbsUpK = FMath::Abs(UpcomingSignedCurvatureInvM);
        const bool bShouldDefend = (ClosestBehind->SpeedMps - Ego.SpeedMps > 2.0)
            && (TrueChallengerClosingMps > 2.0)
            && (AbsUpK > 0.0018) && (AbsUpK < 0.0045);
        if (bShouldDefend || InOutMemory.DefendHoldTimerS > 0.0)
        {
            if (InOutMemory.DefendHoldTimerS <= 0.0)
            {
                const double CornerInsideSign = (UpcomingSignedCurvatureInvM > 0.0) ? 1.0 : -1.0;
                InOutMemory.DefendShiftM = CornerInsideSign * (0.40 + Personality.DefenseAssertiveness * 0.45);
                InOutMemory.DefendHoldTimerS = 1.2;
            }
            const double TargetLat = FMath::Clamp(PlannedLineLateralM + InOutMemory.DefendShiftM, -SafeHalfW, SafeHalfW);
            FinalizeTargetTrackLateral(TargetLat, 1.4, ERacecraftState::Defending,
                0.0, ClosestBehind->CarIndex, false);
            return Out;
        }
    }

    // 4. Free air: smoothly return onto optimal personality racing line (while retaining any long-range AeroDraft).
    InOutMemory.ChosenPassSign = 0;
    InOutMemory.TargetCarIndex = INDEX_NONE;
    InOutMemory.LastDesiredOffsetM = 0.0;
    return Out;
}

void FCarTelemetryStats::Reset()
{
    *this = FCarTelemetryStats();
}

void FCarTelemetryStats::Record(double Dt, int32 LapIndex, double StationM, double SpeedKph,
    float Throttle, float Brake, float Steer,
    const TourDrive::FDriverTelemetry& DriverTel, ERacecraftState State,
    const TourTrackRegistry::FTelemetryCornerZone* TrackZones)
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
        const double Z0Brk0 = TrackZones ? TrackZones[0].BrakeWindowStartM : 120.0;
        const double Z0Brk1 = TrackZones ? TrackZones[0].BrakeWindowEndM : 300.0;
        const double Z1Brk0 = TrackZones ? TrackZones[1].BrakeWindowStartM : 1550.0;
        const double Z1Brk1 = TrackZones ? TrackZones[1].BrakeWindowEndM : 2020.0;
        const double Z1Apx0 = TrackZones ? TrackZones[1].ApexWindowStartM : 1880.0;
        const double Z1Apx1 = TrackZones ? TrackZones[1].ApexWindowEndM : 2120.0;
        const double Z2Brk0 = TrackZones ? TrackZones[2].BrakeWindowStartM : 4620.0;
        const double Z2Brk1 = TrackZones ? TrackZones[2].BrakeWindowEndM : 5020.0;
        const double Z2Apx0 = TrackZones ? TrackZones[2].ApexWindowStartM : 4860.0;
        const double Z2Apx1 = TrackZones ? TrackZones[2].ApexWindowEndM : 5100.0;
        const double Z2Ext0 = TrackZones ? TrackZones[2].ExitWindowStartM : 5100.0;
        const double Z2Ext1 = TrackZones ? TrackZones[2].ExitWindowEndM : 5175.0;

        // Zone 0 heavy braking (Silverstone Abbey / Spa La Source)
        if (AbbeyBrakeStartM < 0.0 && StationM >= Z0Brk0 && StationM <= Z0Brk1 && Brake > 0.15f)
            AbbeyBrakeStartM = StationM;
        // Zone 1 heavy braking (Silverstone Brooklands / Spa Les Combes)
        if (BrooklandsBrakeStartM < 0.0 && StationM >= Z1Brk0 && StationM <= Z1Brk1 && Brake > 0.20f)
            BrooklandsBrakeStartM = StationM;
        if (StationM >= Z1Apx0 && StationM <= Z1Apx1)
            BrooklandsMinKph = FMath::Min(BrooklandsMinKph, SpeedKph);
        // Zone 2 heavy braking (Silverstone Stowe / Spa Bus Stop)
        if (StoweBrakeStartM < 0.0 && StationM >= Z2Brk0 && StationM <= Z2Brk1 && Brake > 0.20f)
            StoweBrakeStartM = StationM;
        if (StationM >= Z2Apx0 && StationM <= Z2Apx1)
            StoweMinKph = FMath::Min(StoweMinKph, SpeedKph);
        if (StationM >= Z2Ext0 && StationM <= Z2Ext1)
            StoweExitKph = FMath::Max(StoweExitKph, SpeedKph);
    }
}
}
