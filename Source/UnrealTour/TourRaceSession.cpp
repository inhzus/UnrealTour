#include "TourRaceSession.h"
#include "AI/TourAISpatialField.h"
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
    return TourAI::FTourAISpatialField::WrapStationDeltaM(EgoStationM, OtherStationM, TrackLengthM);
}

namespace
{
    double UpdateAndGetRivalLatVel(TourRace::FRacecraftMemory& Mem, int32 CarIndex, double LateralM, double SafeDt)
    {
        int32 SlotIdx = INDEX_NONE;
        int32 FreeIdx = INDEX_NONE;
        uint32 OldestStamp = TNumericLimits<uint32>::Max();
        int32 OldestIdx = 0;

        for (int32 I = 0; I < Mem.RivalMotion.Num(); ++I)
        {
            const auto& Entry = Mem.RivalMotion[I];
            if (Entry.CarIndex == CarIndex)
            {
                SlotIdx = I;
                break;
            }
            if (Entry.CarIndex == INDEX_NONE && FreeIdx == INDEX_NONE)
            {
                FreeIdx = I;
            }
            if (Entry.LastTickStamp < OldestStamp)
            {
                OldestStamp = Entry.LastTickStamp;
                OldestIdx = I;
            }
        }

        if (SlotIdx == INDEX_NONE)
        {
            SlotIdx = (FreeIdx != INDEX_NONE) ? FreeIdx : OldestIdx;
            Mem.RivalMotion[SlotIdx].CarIndex = CarIndex;
            Mem.RivalMotion[SlotIdx].PrevLateralM = LateralM;
            Mem.RivalMotion[SlotIdx].LateralVelMps = 0.0;
            Mem.RivalMotion[SlotIdx].LastTickStamp = Mem.TickCounter;
            return 0.0;
        }

        auto& Tracked = Mem.RivalMotion[SlotIdx];
        const double RawVel = FMath::Clamp((LateralM - Tracked.PrevLateralM) / SafeDt, -4.5, 4.5);
        const double Alpha = FMath::Clamp(SafeDt / (0.18 + SafeDt), 0.0, 1.0);
        Tracked.LateralVelMps = FMath::Lerp(Tracked.LateralVelMps, RawVel, Alpha);
        Tracked.PrevLateralM = LateralM;
        Tracked.LastTickStamp = Mem.TickCounter;
        return Tracked.LateralVelMps;
    }

    const TourRace::FCarTrackState* FindCarByIndex(const TArray<TourRace::FCarTrackState>& AllCars, int32 CarIndex)
    {
        for (const auto& Car : AllCars)
        {
            if (Car.CarIndex == CarIndex) return &Car;
        }
        return nullptr;
    }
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
    FRacecraftMemory& InOutMemory,
    const TourAI::FTrackPreviewView* TrackPreview)
{
    FRacecraftDecision Out;
    Out.State = ERacecraftState::FreeAir;
    Out.Maneuver = TourAI::EManeuverType::Clear;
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
    ++InOutMemory.TickCounter;
    InOutMemory.HoldTimerS = FMath::Max(0.0, InOutMemory.HoldTimerS - SafeDt);
    InOutMemory.DefendHoldTimerS = FMath::Max(0.0, InOutMemory.DefendHoldTimerS - SafeDt);

    if (InOutMemory.bHasPrevEgoLat)
    {
        const double RawEgoVel = FMath::Clamp((Ego.LateralM - InOutMemory.PrevEgoLateralM) / SafeDt, -4.5, 4.5);
        const double VelAlpha = FMath::Clamp(SafeDt / (0.18 + SafeDt), 0.0, 1.0);
        InOutMemory.EgoLateralVelMps = FMath::Lerp(InOutMemory.EgoLateralVelMps, RawEgoVel, VelAlpha);
    }
    else
    {
        InOutMemory.EgoLateralVelMps = 0.0;
        InOutMemory.bHasPrevEgoLat = true;
    }
    InOutMemory.PrevEgoLateralM = Ego.LateralM;

    // Build zero-heap 360-degree spatial field, 3.5 s kinodynamic neighbor trajectories,
    // realistic 65-70 m GT3 wake sample, and 8-horizon dynamic corridor slice graph.
    TourAI::FTrackPreviewView LocalPreview;
    if (TrackPreview)
    {
        LocalPreview = *TrackPreview;
    }
    else
    {
        LocalPreview.TrackLengthM = TrackLengthM;
        LocalPreview.FallbackHalfWidthM = TrackHalfWidthM;
        LocalPreview.FallbackPlanLatM = PlannedLineLateralM;
        LocalPreview.FallbackUpcomingK = UpcomingSignedCurvatureInvM;
        LocalPreview.FallbackSpeedMps = FMath::Max(15.0, Ego.SpeedMps);
    }

    constexpr int32 MaxStackCars = 16;
    TStaticArray<TourAI::FCarKinematicInput, MaxStackCars> KinCars;
    int32 NumKinCars = 0;
    TourAI::FCarKinematicInput EgoKin;
    EgoKin.CarIndex = Ego.CarIndex;
    EgoKin.StationM = Ego.StationM;
    EgoKin.LateralM = Ego.LateralM;
    EgoKin.SpeedMps = Ego.SpeedMps;
    EgoKin.AccelMps2 = Ego.AccelMps2;
    EgoKin.LateralVelMps = InOutMemory.EgoLateralVelMps;
    EgoKin.HalfWidthM = Ego.HalfWidthM;
    EgoKin.HalfLengthM = Ego.HalfLengthM;

    for (const FCarTrackState& Car : AllCars)
    {
        if (NumKinCars >= MaxStackCars) break;
        TourAI::FCarKinematicInput& K = KinCars[NumKinCars++];
        K.CarIndex = Car.CarIndex;
        K.StationM = Car.StationM;
        K.LateralM = Car.LateralM;
        K.SpeedMps = Car.SpeedMps;
        K.AccelMps2 = Car.AccelMps2;
        K.LateralVelMps = (Car.CarIndex == Ego.CarIndex)
            ? InOutMemory.EgoLateralVelMps
            : UpdateAndGetRivalLatVel(InOutMemory, Car.CarIndex, Car.LateralM, SafeDt);
        K.HalfWidthM = Car.HalfWidthM;
        K.HalfLengthM = Car.HalfLengthM;
    }

    TourAI::FSpatialField SpatialField;
    TourAI::FTourAISpatialField::BuildSpatialField(EgoKin, KinCars.GetData(), NumKinCars, LocalPreview, SpatialField);

    // Compute three physical curvature horizons directly from LocalPreview (zero heap):
    //   - NearCurvAbs (0..45 m): straight-approach overtake initiation (Kemmel/Hangar/Wellington)
    //     so 165 m far-field sweeper preview never cancels straight braking-zone pull-outs.
    //   - MidCurvAbs (0..85 m): corner turn-in, hairpin entry, and side-by-side door clearance
    //     so trailing cars respect FIA no-overlap turn-in and hairpin squeezes cleanly before apex.
    //   - AbsUpcomingKGlobal (90..165 m): aero-committed sweepers (Eau Rouge/Maggotts) & corner edge cap.
    const double AbsUpcomingKGlobal = FMath::Abs(UpcomingSignedCurvatureInvM);
    double NearCurvAbs = AbsUpcomingKGlobal;
    double MidCurvAbs = AbsUpcomingKGlobal;
    if (LocalPreview.HasSamples())
    {
        NearCurvAbs = 0.0;
        MidCurvAbs = 0.0;
        for (double DistM : { 0.0, 22.0, 45.0, 68.0, 85.0 })
        {
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = 7.2, RAcc = 0.0;
            TourAI::FTourAISpatialField::SampleTrackPreview(LocalPreview, Ego.StationM + DistM, RV, RK, RLat, RHw, RAcc);
            const double AbsRK = FMath::Abs(RK);
            if (DistM <= 45.5) NearCurvAbs = FMath::Max(NearCurvAbs, AbsRK);
            MidCurvAbs = FMath::Max(MidCurvAbs, AbsRK);
        }
    }

    // Release legal asphalt width from FTourCircuitSurvey::HalfWidthsCm (4.15 m straight / 3.65 m corner,
    // replacing AI 2.0's 3.45 m cap while staying strictly inside < 5.55 m Spa / < 5.75 m Silverstone limits).
    const double BaseLegalHalfW = TourAI::FTourAISpatialField::ComputeLegalSafeHalfWidthM(TrackHalfWidthM, Ego.HalfWidthM, 0.85);
    const double SafeHalfW = (AbsUpcomingKGlobal > 0.0055)
        ? FMath::Min(BaseLegalHalfW, 3.65) : BaseLegalHalfW;
    const double ComputedAeroDraft = SpatialField.Wake.DraftFactor;
    const double DirtyAirDownforceScale = SpatialField.Wake.TotalDownforceScale;

    Out.NearestGapM = SpatialField.NearestGapM;
    Out.MinTtcS = SpatialField.MinOverallTtcS;
    Out.AeroDraft = ComputedAeroDraft;
    Out.DriverInput.AeroDraft = ComputedAeroDraft;

    // Realistic GT3 kinematic braking budget for anti-rear-end inline following (m/s^2).
    constexpr double FollowBrakeDecelStraightMps2 = 11.5;
    constexpr double FollowBrakeDecelCornerMps2 = 7.2;
    constexpr double FollowBrakeDecelApexMps2 = 3.8;
    const double HardBumperBufferM = FMath::Clamp(0.052 * Ego.SpeedMps, 1.85, (Ego.SpeedMps > 76.0) ? 3.85 : 2.95);
    // Standing-start launch corridor constants (100% preserved from Standing Start Phase 2D/3).
    constexpr double LaunchHoldEndM = 45.0;
    constexpr double LaunchBlendEndM = 130.0;
    constexpr double LaunchMaxTimeS = 4.6;

    // Resolve closest operational cars from the 360-degree SpatialField.
    const TourAI::FNeighborPrediction* SidePred = (SpatialField.ClosestSideIdx != INDEX_NONE)
        ? &SpatialField.Neighbors[SpatialField.ClosestSideIdx] : nullptr;
    const TourAI::FNeighborPrediction* LeftSidePred = (SpatialField.ClosestLeftSideIdx != INDEX_NONE)
        ? &SpatialField.Neighbors[SpatialField.ClosestLeftSideIdx] : nullptr;
    const TourAI::FNeighborPrediction* RightSidePred = (SpatialField.ClosestRightSideIdx != INDEX_NONE)
        ? &SpatialField.Neighbors[SpatialField.ClosestRightSideIdx] : nullptr;
    const TourAI::FNeighborPrediction* AheadPred = (SpatialField.ClosestAheadIdx != INDEX_NONE)
        ? &SpatialField.Neighbors[SpatialField.ClosestAheadIdx] : nullptr;
    const TourAI::FNeighborPrediction* InlineAheadPred = (SpatialField.ClosestInlineAheadIdx != INDEX_NONE)
        ? &SpatialField.Neighbors[SpatialField.ClosestInlineAheadIdx] : nullptr;
    const TourAI::FNeighborPrediction* BehindPred = (SpatialField.ClosestBehindIdx != INDEX_NONE)
        ? &SpatialField.Neighbors[SpatialField.ClosestBehindIdx] : nullptr;

    const FCarTrackState* ClosestSide = SidePred ? FindCarByIndex(AllCars, SidePred->CarIndex) : nullptr;
    const FCarTrackState* ClosestLeftSide = LeftSidePred ? FindCarByIndex(AllCars, LeftSidePred->CarIndex) : nullptr;
    const FCarTrackState* ClosestRightSide = RightSidePred ? FindCarByIndex(AllCars, RightSidePred->CarIndex) : nullptr;
    const FCarTrackState* ClosestAhead = AheadPred ? FindCarByIndex(AllCars, AheadPred->CarIndex) : nullptr;
    const FCarTrackState* ClosestInlineAhead = (InlineAheadPred && (!AheadPred || InlineAheadPred->CarIndex != AheadPred->CarIndex))
        ? FindCarByIndex(AllCars, InlineAheadPred->CarIndex) : nullptr;
    const FCarTrackState* ClosestBehind = BehindPred ? FindCarByIndex(AllCars, BehindPred->CarIndex) : nullptr;

    const double BestAheadGapM = AheadPred ? AheadPred->InitialBumperGapM : 1.e9;
    const double BestAheadDs = AheadPred ? AheadPred->InitialDsM : 1.e9;
    const double BestBehindGapM = BehindPred ? BehindPred->InitialBumperGapM : 1.e9;

    auto FinalizeTargetTrackLateral = [&](double DesiredTrackLatM, double BlendRateMps, ERacecraftState State,
        TourAI::EManeuverType Maneuver, double SpeedCapMps, int32 OpponentIdx, bool bSideBySide,
        bool bHasLead = false, double LeadAccelMps2 = 0.0, double GapErrorM = 0.0)
    {
        const double ClampedTrackLat = DesiredTrackLatM == PlannedLineLateralM
            ? PlannedLineLateralM : FMath::Clamp(DesiredTrackLatM, -SafeHalfW, SafeHalfW);
        const double LineOffsetM = ClampedTrackLat - PlannedLineLateralM;
        Out.State = State;
        Out.Maneuver = Maneuver;
        Out.PrimaryOpponentIndex = OpponentIdx;
        Out.bSideBySide = bSideBySide;
        Out.AeroDraft = ComputedAeroDraft;
        Out.DriverInput.LateralOffsetM = LineOffsetM;
        Out.DriverInput.TargetTrackLateralM = ClampedTrackLat;
        Out.DriverInput.bUseTrackCenterlineLat = (State == ERacecraftState::Overtaking
            || State == ERacecraftState::SideBySide);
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

    // Reset FIA one-move defensive latch once Ego enters a corner or shakes off rear threats.
    if (AbsUpcomingKGlobal > 0.0065 || !ClosestBehind || BestBehindGapM > 36.0)
    {
        InOutMemory.DefendMovesUsedThisStraight = 0;
    }

    // 0. Standing-start Launch Corridor Phase (100% preserved).
    const bool bNearStartGrid = (Ego.TotalProgressM < 260.0)
        && ((Ego.StationM > TrackLengthM * 0.85) || (Ego.StationM < 155.0));
    const double LaunchMetricM = bNearStartGrid
        ? ((Ego.StationM > TrackLengthM * 0.5) ? (Ego.StationM - TrackLengthM) : Ego.StationM)
        : Ego.TotalProgressM;
    const bool bInLaunchCorridor = !Ego.bStartHold && (Ego.LapCount == 0)
        && (Ego.RaceElapsedS >= 0.0) && (Ego.TotalProgressM < 260.0)
        && (Ego.RaceElapsedS < LaunchMaxTimeS || LaunchMetricM < LaunchBlendEndM)
        && (FMath::Abs(Ego.GridLateralOffsetM) > 0.25);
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
            const double WideGridBrakeMargin = (FMath::Abs(Ego.GridLateralOffsetM) > 2.4) ? 3.80 : 1.95;
            const double InlineThresh = Ego.HalfWidthM + ClosestAhead->HalfWidthM
                + (bLeadBrakingLaunch ? WideGridBrakeMargin : 0.65);
            const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
            const double LaunchGuardM = bLeadBrakingLaunch ? 24.0 : 14.0;
            if (AbsDn < InlineThresh && (BestAheadGapM < HardBumperBufferM + 1.2 || bLeadBrakingLaunch || (ClosingMps > 0.4 && BestAheadGapM < LaunchGuardM))
                && BestAheadGapM < LaunchGuardM)
            {
                const double SafeGap = FMath::Max(0.0, BestAheadGapM - HardBumperBufferM);
                if (bLeadBrakingLaunch)
                {
                    const double AheadAcc = FMath::Clamp(ClosestAhead->AccelMps2, -16.0, 0.0);
                    const double ExcessDecel = FMath::Clamp(14.0 * DirtyAirDownforceScale + AheadAcc, 1.4, 6.0);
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
            SpeedCapMps > 0.0 ? TourAI::EManeuverType::Drafting : TourAI::EManeuverType::Clear,
            SpeedCapMps, OppIdx, false, bHasLead, LeadAccel, GapErr);
        InOutMemory.LastDesiredOffsetM = 0.0;
        return Out;
    }

    // 1. Highest priority: SIDE-BY-SIDE 2-Wide / 3-Wide Corridor Partitioning & strict 1-car-width respect.
    //    Uses full legal asphalt width ([-SafeHalfW, +SafeHalfW]) so two GT3 cars race cleanly 2-wide
    //    through braking zones & corners instead of prematurely aborting via AI 2.0's corner-wedge lockout.
    const bool bLap1T1PackFunnel = (Ego.LapCount == 0)
        && (Ego.TotalProgressM < 550.0)
        && (FMath::Abs(Ego.GridLateralOffsetM) > 0.25)
        && ((Ego.StationM < 550.0) || (Ego.StationM > TrackLengthM * 0.85));

    // Track-agnostic high-speed aero-committed sweeper detector (Eau Rouge/Raidillon, Blanchimont,
    // Maggotts, Abbey) using ACTUAL planned corner speed V_ref(s) along [0, 200 m] rather than
    // pre-braking straight speed. Heavy braking zones (Stowe, Les Combes, Brooklands, Bus Stop)
    // drop below 44 m/s with strong braking deceleration and are NEVER locked out!
    bool bHighSpeedSweeperAhead = false;
    if (LocalPreview.HasSamples())
    {
        double MinRefV = 999.0;
        double MinRefAcc = 99.0;
        double PeakAeroLatG = 0.0;
        for (double DistM : { 0.0, 25.0, 50.0, 75.0, 100.0, 125.0, 165.0, 200.0 })
        {
            double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = 7.2, RAcc = 0.0;
            TourAI::FTourAISpatialField::SampleTrackPreview(LocalPreview, Ego.StationM + DistM, RV, RK, RLat, RHw, RAcc);
            MinRefV = FMath::Min(MinRefV, RV);
            MinRefAcc = FMath::Min(MinRefAcc, RAcc);
            if (DistM <= 125.5 && RV > 42.0)
            {
                const double LocalAeroG = (RV * RV * FMath::Abs(RK)) / 9.81;
                PeakAeroLatG = FMath::Max(PeakAeroLatG, LocalAeroG);
            }
        }
        bHighSpeedSweeperAhead = (MinRefV > 42.0 && MinRefAcc > -5.5 && PeakAeroLatG > 1.22 && Ego.SpeedMps > 42.0);
    }
    if (ClosestSide)
    {
        const double AbsUpcomingKSide = MidCurvAbs;
        const double CornerExtraClearM = (AbsUpcomingKSide > 0.012) ? 0.56
            : ((AbsUpcomingKSide > 0.0055) ? 0.30 : 0.0);
        const double Lap1ExtraClearM = bLap1T1PackFunnel ? 0.20 : 0.0;
        const double DoorBufferM = FMath::Max(0.85, Personality.SideBySideClearanceM * 0.95) + CornerExtraClearM + Lap1ExtraClearM;
        const double MinLatSpacingM = Ego.HalfWidthM + ClosestSide->HalfWidthM + DoorBufferM;
        double DesiredTrackLat = PlannedLineLateralM;
        double SqueezeYieldCapMps = 0.0;
        const double SideDs = WrapStationDeltaM(Ego.StationM, ClosestSide->StationM, TrackLengthM);
        const double AbsDnSide = FMath::Abs(ClosestSide->LateralM - Ego.LateralM);
        const double SideCombinedHalfW = Ego.HalfWidthM + ClosestSide->HalfWidthM;

        if (ClosestLeftSide && ClosestRightSide)
        {
            // 3-wide bilateral corridor centering + self-preservation strategic lift before narrowing bends.
            const double LeftEdge = ClosestLeftSide->LateralM + Ego.HalfWidthM + ClosestLeftSide->HalfWidthM;
            const double RightEdge = ClosestRightSide->LateralM - Ego.HalfWidthM - ClosestRightSide->HalfWidthM;
            DesiredTrackLat = 0.5 * (LeftEdge + RightEdge);
            const double CorridorRoomM = RightEdge - LeftEdge;
            if (CorridorRoomM < 1.25 || ((AbsUpcomingKSide > 0.0055 || bLap1T1PackFunnel) && CorridorRoomM < 2.00))
            {
                SqueezeYieldCapMps = FMath::Max(6.0, FMath::Min(ClosestLeftSide->SpeedMps, ClosestRightSide->SpeedMps) - 2.2);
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

            // Yield in 2-wide ONLY when physically required:
            //  (a) True physical asphalt edge pinch (road cannot fit 2 cars + 0.42 m clearance);
            //  (b) Tight corner / chicane door squeeze where actual door-to-door clearance narrows < 0.55 m
            //      (or < 0.72 m in slow hairpins R < 65 m) — trailing car slots cleanly behind with 0 contact;
            //  (c) Lap 1 T1 standing-start pack funnel with tight lateral margin under heavy braking.
            const double ClampedDesiredLat = FMath::Clamp(DesiredTrackLat, -SafeHalfW, SafeHalfW);
            const double AchievableLatClear = FMath::Abs(ClampedDesiredLat - ClosestSide->LateralM);
            const bool bTrackEdgePinch = AchievableLatClear < (SideCombinedHalfW + 0.42);
            const bool bTightHairpinDoorSqueeze = (Ego.SpeedMps < 36.0) && (AbsUpcomingKSide > 0.014)
                && (AbsDnSide < SideCombinedHalfW + 0.72)
                && (SideDs > 0.20 || (FMath::Abs(SideDs) <= 0.20 && Ego.CarIndex > ClosestSide->CarIndex));
            const bool bCornerDoorProximityYield = (AbsUpcomingKSide > 0.0060)
                && (AbsDnSide < SideCombinedHalfW + ((AbsUpcomingKSide > 0.010) ? 0.80 : 0.60))
                && (SideDs > 0.15 || (AbsUpcomingKSide > 0.012 && FMath::Abs(SideDs) <= 0.15 && Ego.CarIndex > ClosestSide->CarIndex));
            const bool bLap1T1BrakingSqueeze = bLap1T1PackFunnel
                && (SideDs > 0.15 || (FMath::Abs(SideDs) <= 0.15 && Ego.CarIndex > ClosestSide->CarIndex))
                && (AbsUpcomingKSide > 0.0045 || ClosestSide->AccelMps2 < -1.5 || bHighSpeedSweeperAhead);
            // Aero-committed sweeper self-preservation (Eau Rouge/Raidillon, Blanchimont, Maggotts):
            // trailing car executes a smooth early strategic lift to slot cleanly single-file before
            // a > 150 km/h, > 1.22 g blind/compression sweeper instead of washing 2-wide into Armco.
            const bool bHighSpeedSweeperSideYield = bHighSpeedSweeperAhead
                && (SideDs > 0.10 || (FMath::Abs(SideDs) <= 0.10 && Ego.CarIndex > ClosestSide->CarIndex));
            if ((bTrackEdgePinch && SideDs > -0.60) || bTightHairpinDoorSqueeze || bCornerDoorProximityYield
                || bLap1T1BrakingSqueeze || bHighSpeedSweeperSideYield)
            {
                const double YieldDropMps = bHighSpeedSweeperSideYield ? 3.2 : 2.6;
                SqueezeYieldCapMps = FMath::Max(5.0, ClosestSide->SpeedMps - YieldDropMps);
            }
        }

        // Anti-rear-end guard against EVERY car ahead in Ego's lane in the 360-degree spatial field
        // (so in 4-car/8-car packs a side-by-side car can never mask a 3rd car braking directly ahead!).
        double SpeedCapMps = SqueezeYieldCapMps;
        bool bHasLead = (SqueezeYieldCapMps > 0.0 && SideDs > 0.0);
        double LeadAccel = bHasLead ? ClosestSide->AccelMps2 : 0.0;
        double GapErr = bHasLead ? -1.5 : 0.0;
        for (int32 NIdx = 0; NIdx < SpatialField.NumNeighbors; ++NIdx)
        {
            const TourAI::FNeighborPrediction& Nb = SpatialField.Neighbors[NIdx];
            if (Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapM >= 32.0) continue;
            const FCarTrackState* AheadCar = FindCarByIndex(AllCars, Nb.CarIndex);
            if (!AheadCar) continue;
            const double DnAhead = FMath::Abs(AheadCar->LateralM - Ego.LateralM);
            const double AheadCombW = Ego.HalfWidthM + AheadCar->HalfWidthM;
            const double GapM = Nb.InitialBumperGapM;
            if (AheadCar->CarIndex == ClosestSide->CarIndex)
            {
                const bool bLeadBrakingStagger = AheadCar->AccelMps2 < -1.0;
                const double StaggerLatMargin = (bLeadBrakingStagger && (AbsUpcomingKSide > 0.008 || bLap1T1PackFunnel)) ? 0.95 : 0.30;
                if (AbsDnSide < SideCombinedHalfW + StaggerLatMargin && GapM < (bLeadBrakingStagger ? 16.0 : 12.0))
                {
                    const double SafeGap = FMath::Max(0.0, GapM - HardBumperBufferM);
                    double AheadCap = 0.0;
                    if (GapM <= HardBumperBufferM)
                    {
                        AheadCap = FMath::Max(4.0, AheadCar->SpeedMps - 2.6 * (HardBumperBufferM - GapM) - 0.8);
                    }
                    else if (bLeadBrakingStagger)
                    {
                        const double AheadAcc = FMath::Clamp(AheadCar->AccelMps2, -16.0, 0.0);
                        const double EgoMaxBrake = ((AbsUpcomingKSide > 0.005) ? 11.5 : 15.6) * DirtyAirDownforceScale;
                        const double MinFloor = FMath::Lerp(0.18, 1.05, FMath::Clamp((GapM - 5.5) / 6.5, 0.0, 1.0));
                        const double ExcessDecel = FMath::Clamp(EgoMaxBrake + AheadAcc, MinFloor, 5.5);
                        AheadCap = AheadCar->SpeedMps + FMath::Sqrt(2.0 * ExcessDecel * SafeGap);
                    }
                    else
                    {
                        AheadCap = AheadCar->SpeedMps + FMath::Sqrt(2.0 * 3.5 * SafeGap);
                    }
                    if (SpeedCapMps <= 0.0 || AheadCap < SpeedCapMps)
                    {
                        SpeedCapMps = AheadCap;
                        bHasLead = true;
                        LeadAccel = AheadCar->AccelMps2;
                        GapErr = GapM - (HardBumperBufferM + 2.0);
                    }
                }
                continue;
            }
            const bool bAheadInOurLane = (DnAhead < AheadCombW + 0.65) || (Nb.MinTtcS < 2.0);
            if (bAheadInOurLane)
            {
                const bool bLeadBrakingSide = AheadCar->AccelMps2 < -1.0;
                double AheadCap = 0.0;
                if (GapM <= HardBumperBufferM)
                {
                    AheadCap = FMath::Max(4.0, AheadCar->SpeedMps - 2.6 * (HardBumperBufferM - GapM) - 0.8);
                }
                else if (bLeadBrakingSide)
                {
                    const double AheadAcc = FMath::Clamp(AheadCar->AccelMps2, -16.0, 0.0);
                    const double EgoMaxBrake = ((AbsUpcomingKSide > 0.005) ? 11.5 : 15.6) * DirtyAirDownforceScale;
                    const double MinFloor = FMath::Lerp(0.18, 1.05, FMath::Clamp((GapM - 5.5) / 6.5, 0.0, 1.0));
                    const double ExcessDecel = FMath::Clamp(EgoMaxBrake + AheadAcc, MinFloor, 5.5);
                    const double SafeGap = FMath::Max(0.0, GapM - HardBumperBufferM);
                    AheadCap = AheadCar->SpeedMps + FMath::Sqrt(2.0 * ExcessDecel * SafeGap);
                }
                else
                {
                    const double SafeGap = FMath::Max(0.0, GapM - HardBumperBufferM);
                    AheadCap = FMath::Sqrt(FMath::Max(0.0, AheadCar->SpeedMps * AheadCar->SpeedMps
                        + 2.0 * FollowBrakeDecelStraightMps2 * SafeGap));
                }
                if (SpeedCapMps <= 0.0 || AheadCap < SpeedCapMps)
                {
                    SpeedCapMps = AheadCap;
                    bHasLead = true;
                    LeadAccel = AheadCar->AccelMps2;
                    GapErr = GapM - (HardBumperBufferM + 2.5);
                }
            }
        }

        // Preserve pass target memory while side-by-side so post-pass safe rejoin knows who we passed.
        if (InOutMemory.TargetCarIndex == ClosestSide->CarIndex || InOutMemory.ChosenPassSign == 0)
        {
            InOutMemory.TargetCarIndex = ClosestSide->CarIndex;
            InOutMemory.ChosenPassSign = (Ego.LateralM >= ClosestSide->LateralM) ? +1 : -1;
            InOutMemory.HoldTimerS = FMath::Max(InOutMemory.HoldTimerS, 1.4);
        }

        FinalizeTargetTrackLateral(DesiredTrackLat, 4.0, ERacecraftState::SideBySide,
            TourAI::EManeuverType::SustainedSideBySide,
            SpeedCapMps, ClosestSide->CarIndex, true, bHasLead, LeadAccel, GapErr);
        return Out;
    }

    // 2. Second priority: CAR AHEAD — Predictive-Corridor Overtaking & Continuous TTC Safety.
    //    Eliminates AI 2.0's overtake-killing bAheadBraking cancellation, 3.95 m EffectiveInlineM,
    //    and 7.5 m bConvergingLaterally lockouts via 2-4 s kinodynamic trajectory prediction.
    if (ClosestAhead && AheadPred)
    {
        const double Dn = ClosestAhead->LateralM - Ego.LateralM; // + = ahead car is to our right
        const double AbsDn = FMath::Abs(Dn);
        const double CombinedHalfW = Ego.HalfWidthM + ClosestAhead->HalfWidthM;
        const double MinLatSpacingM = CombinedHalfW + FMath::Max(0.85, Personality.SideBySideClearanceM * 0.92);
        const double ClosingMps = Ego.SpeedMps - ClosestAhead->SpeedMps;
        const double DesiredFollowGapM = FMath::Max(Personality.MinFollowGapM, Ego.SpeedMps * Personality.FollowingGapTimeS);

        const double PhaseLeadS = FMath::Clamp(BestAheadDs / FMath::Max(Ego.SpeedMps, 12.0), 0.0, 0.45);
        const double AheadAccelClamped = FMath::Clamp(ClosestAhead->AccelMps2, -16.0, 10.0);
        const double TrueClosingMps = ClosingMps + AheadAccelClamped * PhaseLeadS;
        const bool bAheadBraking = AheadAccelClamped < -1.2;

        const double AbsUpcomingK = AbsUpcomingKGlobal;
        const bool bTightHairpin = MidCurvAbs > 0.019;
        bool bHighSpeedSweeper = bHighSpeedSweeperAhead;
        if (!LocalPreview.HasSamples())
        {
            const double FallbackLatG = (Ego.SpeedMps * Ego.SpeedMps * AbsUpcomingK) / 9.81;
            bHighSpeedSweeper = (!bAheadBraking && Ego.SpeedMps > 46.0 && AbsUpcomingK > 0.0040
                && AbsUpcomingK < 0.012 && FallbackLatG > 1.25);
        }

        // Only clear committed pass hysteresis on high-speed aero sweepers or Lap 1 T1 braking funnels —
        // NEVER kill an active racing overtaking pull-out just because the car ahead hits the brakes!
        if (bHighSpeedSweeper || (bLap1T1PackFunnel && bAheadBraking))
        {
            InOutMemory.HoldTimerS = 0.0;
        }

        const bool bAlreadyCommitted = (InOutMemory.HoldTimerS > 0.0)
            && (InOutMemory.TargetCarIndex == ClosestAhead->CarIndex)
            && (InOutMemory.ChosenPassSign != 0)
            && !bHighSpeedSweeper
            && (BestAheadGapM < 24.0);

        // Require enough bumper room (>= 3.0 m) before initiating a brand-new lateral pull-out from directly behind
        // so we never clip the lead car's rear corner while swinging out; already-committed or laterally offset
        // cars continue seamlessly.
        const bool bClearToPullOut = bAlreadyCommitted
            || (AbsDn >= CombinedHalfW + 0.30)
            || (BestAheadGapM >= 3.0);

        // Slipstream pull-out timing: stay tucked in the wake until <= 10.5 m bumper gap (or <= 14 m when
        // closing >= 1.60 m/s) to maximize +4-8 km/h tow overspeed down Kemmel / Hangar / Wellington!
        const bool bHasClosingPace = !bTightHairpin && !bHighSpeedSweeper && bClearToPullOut
            && (!bLap1T1PackFunnel || (!bAheadBraking && ClosingMps > 2.0))
            && ((ClosingMps > 1.85 && BestAheadGapM < 24.0)
                || (ClosingMps > 1.35 && BestAheadGapM < 13.5))
            && (TrueClosingMps > Personality.OvertakeCommitThresholdMps * 0.70);
        const bool bSlipstreamAttack = (NearCurvAbs < 0.0055) && !bHighSpeedSweeper && bClearToPullOut
            && !bLap1T1PackFunnel
            && (ComputedAeroDraft >= 0.14)
            && ((BestAheadGapM < 10.5 && ClosingMps > 0.55 && TrueClosingMps > 0.45)
                || (BestAheadGapM < 14.0 && ClosingMps > 1.60 && TrueClosingMps > 1.00))
            && (Ego.AccelMps2 > -2.5);
        // FIA Anti-Dive-Bomb braking-zone entry rule:
        // Allow braking-zone pull-outs on straight braking approaches (NearCurvAbs < 0.0055, BEFORE turn-in)
        // when the corridor is clear; never launch a fresh late dive mid-turn-in (NearCurvAbs >= 0.0055)
        // against a car already braking into a slow corner/chicane without prior overlap.
        const bool bBrakingZoneOutbrake = !bTightHairpin && !bHighSpeedSweeper && bClearToPullOut
            && !bLap1T1PackFunnel
            && (NearCurvAbs < 0.0055) && (ClosestAhead->SpeedMps > 28.0) && (BestAheadGapM < 12.5)
            && ((bAheadBraking && ClosingMps > 0.75 && Ego.SpeedMps > 34.0)
                || (BestAheadGapM < 10.0 && ClosingMps > 0.55 && TrueClosingMps > 0.45));

        const bool bWantToAttack = bAlreadyCommitted || bHasClosingPace || bSlipstreamAttack || bBrakingZoneOutbrake;

        // Evaluate Left (-1) and Right (+1) passing corridors using full legal asphalt width
        // and the 3.5 s predictive corridor safety verifier against ALL other cars in the pack.
        const double LeftLaneLat = ClosestAhead->LateralM - MinLatSpacingM;
        const double RightLaneLat = ClosestAhead->LateralM + MinLatSpacingM;

        TourAI::FCandidateLaneSafety LeftSafety;
        TourAI::FCandidateLaneSafety RightSafety;
        const bool bLeftInBounds = (LeftLaneLat >= -SafeHalfW);
        const bool bRightInBounds = (RightLaneLat <= SafeHalfW);
        bool bLeftOpen = false;
        bool bRightOpen = false;

        if (bWantToAttack)
        {
            const bool bRearLeftClose = (SpatialField.ClosestRearLeftIdx != INDEX_NONE
                && SpatialField.Neighbors[SpatialField.ClosestRearLeftIdx].InitialBumperGapM < 6.0);
            const bool bRearRightClose = (SpatialField.ClosestRearRightIdx != INDEX_NONE
                && SpatialField.Neighbors[SpatialField.ClosestRearRightIdx].InitialBumperGapM < 6.0);
            if (bLeftInBounds && !bRearLeftClose)
            {
                LeftSafety = TourAI::FTourAISpatialField::EvaluateCandidateLane(
                    EgoKin, SpatialField, LocalPreview, LeftLaneLat, 3.0, 0.60, ClosestAhead->CarIndex);
                bLeftOpen = LeftSafety.bCorridorOpen && (LeftSafety.MinTtcS >= 1.65);
            }
            if (bRightInBounds && !bRearRightClose)
            {
                RightSafety = TourAI::FTourAISpatialField::EvaluateCandidateLane(
                    EgoKin, SpatialField, LocalPreview, RightLaneLat, 3.0, 0.60, ClosestAhead->CarIndex);
                bRightOpen = RightSafety.bCorridorOpen && (RightSafety.MinTtcS >= 1.65);
            }
        }

        int32 PassSign = 0;
        if (bWantToAttack && (bLeftOpen || bRightOpen))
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
                    // Both lanes open: combine legal track margin, personality inside/outside bias,
                    // predictive corridor clearance, and current side.
                    const double CornerSign = (AbsUpcomingK > 0.0018)
                        ? (UpcomingSignedCurvatureInvM > 0.0 ? 1.0 : -1.0) : 0.0;
                    const double LeftMargin = LeftLaneLat - (-SafeHalfW);
                    const double RightMargin = SafeHalfW - RightLaneLat;
                    const double RightInsideScore = CornerSign * Personality.InsideDiveBias * 2.4;
                    const double LeftInsideScore = -CornerSign * Personality.InsideDiveBias * 2.4;
                    const double RightSideBonus = (Ego.LateralM > ClosestAhead->LateralM) ? 0.75 : 0.0;
                    const double LeftSideBonus = (Ego.LateralM < ClosestAhead->LateralM) ? 0.75 : 0.0;
                    const double LeftClearBonus = FMath::Clamp(LeftSafety.MinLatClearanceM, 0.0, 2.0) * 0.35;
                    const double RightClearBonus = FMath::Clamp(RightSafety.MinLatClearanceM, 0.0, 2.0) * 0.35;

                    const double ScoreLeft = LeftMargin * 0.55 + LeftInsideScore + LeftSideBonus + LeftClearBonus;
                    const double ScoreRight = RightMargin * 0.55 + RightInsideScore + RightSideBonus + RightClearBonus;
                    PassSign = (ScoreRight >= ScoreLeft) ? +1 : -1;
                }
                InOutMemory.ChosenPassSign = PassSign;
                InOutMemory.TargetCarIndex = ClosestAhead->CarIndex;
                InOutMemory.HoldTimerS = 2.4;
            }
            else
            {
                // Refresh hold hysteresis while actively closing in an open passing corridor.
                if (ClosingMps > 0.35 || AbsDn >= CombinedHalfW + 0.30)
                {
                    InOutMemory.HoldTimerS = FMath::Max(InOutMemory.HoldTimerS, 1.5);
                }
            }
        }

        // Predictive parallel-lane check (replaces AI 2.0's 3.95 m EffectiveInlineM & 7.5 m lockout!):
        // On straights, 0.45 m clean door clearance unlocks full-throttle passing; under straight braking,
        // require 0.80 m clean door clearance and minimal lateral convergence; once actually turning into
        // a tight corner apex (AbsUpcomingK > 0.0065) without longitudinal overlap (BumperGap > 0), honor
        // the FIA Anti-Dive-Bomb gate so Ego never clips the turning lead car's rear quarter!
        const bool bEgoOnChosenPassSide = (PassSign != 0)
            && ((PassSign > 0 && Ego.LateralM > ClosestAhead->LateralM)
                || (PassSign < 0 && Ego.LateralM < ClosestAhead->LateralM));
        const double RelLatClosingMps = (Ego.LateralM > ClosestAhead->LateralM)
            ? (AheadPred->LateralVelMps - InOutMemory.EgoLateralVelMps)
            : (InOutMemory.EgoLateralVelMps - AheadPred->LateralVelMps);
        const bool bCornerOrBrakePhase = bAheadBraking || (NearCurvAbs > 0.0045);
        // FIA Appendix L turn-in overlap gate: on straight braking zones (NearCurvAbs <= 0.0065 and
        // MidCurvAbs <= 0.013), a parallel attacker brakes freely alongside; once at turn-in
        // (NearCurvAbs > 0.0065) or entering a sharp hairpin/chicane (MidCurvAbs > 0.013, e.g. Bruxelles/
        // Village/Bus Stop), require real front-axle overlap (BumperGap <= 0.25 m).
        const bool bNoOverlapTurnInGate = ((NearCurvAbs > 0.0065) || (MidCurvAbs > 0.013))
            && (BestAheadGapM > 0.25)
            && (bAheadBraking || NearCurvAbs > 0.0080 || MidCurvAbs > 0.015);
        const double RequiredParallelDoorM = bCornerOrBrakePhase ? 0.85 : 0.48;
        const double MaxLatClosingMps = bCornerOrBrakePhase ? 0.35 : 0.85;
        const bool bParallelPassEstablished = bEgoOnChosenPassSide
            && !bNoOverlapTurnInGate
            && (AbsDn >= CombinedHalfW + RequiredParallelDoorM)
            && (RelLatClosingMps < MaxLatClosingMps);

        // Predictive trajectory convergence guard (driven by 3.5 s kinodynamic rollout instead of static 7.5 m wall):
        // Engages when Ego is NOT in an established parallel pass AND either Ego is still laterally overlapping
        // Ahead now, OR the 3.5 s rollout predicts trajectories will converge (e.g. heavy braking into Les Combes),
        // OR on Lap 1 T1 pack funnel braking (Abbey / Spa La Source from wide FIA grid boxes).
        const bool bLap1HairpinFunnelConverge = bLap1T1PackFunnel
            && bAheadBraking && (BestAheadGapM > 0.25) && (AbsDn < 7.0);
        const bool bPredictedConvergence = (!bParallelPassEstablished
            && (AheadPred->MinTtcS < 2.35
                || (bAheadBraking && AheadAccelClamped < -10.0 && AheadPred->bPredictedOverlap
                    && AheadPred->MinLatClearanceM < 2.2)))
            || bLap1HairpinFunnelConverge;
        const double InlineClearThreshM = CombinedHalfW + (PassSign != 0 ? RequiredParallelDoorM : 0.75);
        const bool bStillInline = !bParallelPassEstablished
            && ((AbsDn < InlineClearThreshM) || bPredictedConvergence);

        double SpeedCapMps = 0.0;
        const double GapErr = BestAheadGapM - DesiredFollowGapM;
        const double DirtyAirBrakeScale = DirtyAirDownforceScale;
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
        // When actively pulling out into an open parallel lane on a straight while Ahead is NOT braking,
        // keep full throttle right through the pull-out (only guarding close-bumper safety range)
        // so slipstream tow & exit momentum carry cleanly alongside to complete the overtake!
        const double InlineGuardRangeM = bAheadBraking
            ? (FMath::Clamp(0.62 * Ego.SpeedMps, 26.0, MaxInlineRangeM) + DraftExtraRangeM)
            : ((PassSign != 0)
                ? (HardBumperBufferM + 2.2 + 0.55 * FMath::Max(0.0, ClosingMps))
                : 18.0);

        if (bStillInline && BestAheadGapM < InlineGuardRangeM)
        {
            if (BestAheadGapM <= HardBumperBufferM)
            {
                SpeedCapMps = FMath::Max(4.0, ClosestAhead->SpeedMps - 2.6 * (HardBumperBufferM - BestAheadGapM) - 0.8);
            }
            else
            {
                const bool bMatchedBraking = bAheadBraking
                    && (Ego.AccelMps2 <= AheadAccelClamped + 1.2)
                    && (ClosingMps <= 0.4);
                const bool bCornerClosing = (AbsUpcomingK > 0.0042) && (ClosingMps > 0.45);
                const double BaseDecelMps2 = bCornerClosing
                    ? FollowBrakeDecelApexMps2
                    : ((bAheadBraking || AbsUpcomingK > 0.005) ? FollowBrakeDecelCornerMps2 : FollowBrakeDecelStraightMps2);
                const double EffDecelMps2 = BaseDecelMps2 * DirtyAirBrakeScale;
                const double BrakeDeltaMps2 = FMath::Max(0.0, Ego.AccelMps2 - AheadAccelClamped);
                const double DraftReactGain = bHeavySlipstreamClose ? 0.38 : 0.18;
                const double DraftReactM = (ComputedAeroDraft >= 0.12)
                    ? (DraftReactGain * ComputedAeroDraft * FMath::Max(0.0, ClosingMps)) : 0.0;
                const double HeavyDraftBufferM = (bHeavySlipstreamClose && ClosingMps > 2.2) ? 1.0 : 0.0;
                const double ReactionDistM = ((bAheadBraking && !bMatchedBraking)
                    ? (0.34 * FMath::Max(0.0, ClosingMps) + 0.065 * BrakeDeltaMps2)
                    : (bCornerClosing ? (0.35 * ClosingMps) : 0.0)) + DraftReactM + HeavyDraftBufferM;
                const double SafeGapM = FMath::Max(0.0, BestAheadGapM - HardBumperBufferM - ReactionDistM);

                double KinematicCap = 0.0;
                if (bAheadBraking)
                {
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

                constexpr double ReactionHorizonS = 0.55;
                const double PredictedGapM = BestAheadGapM
                    - ReactionHorizonS * FMath::Max(0.0, ClosingMps)
                    - 0.5 * ReactionHorizonS * ReactionHorizonS * (bAheadBraking ? BrakeDeltaMps2 : 0.0);
                if ((!bMatchedBraking || PredictedGapM < HardBumperBufferM + 0.80) && Ego.SpeedMps > KinematicCap)
                {
                    SpeedCapMps = KinematicCap;
                }
                else if ((bAheadBraking && !bMatchedBraking && PredictedGapM < HardBumperBufferM + 0.60)
                    || (bCornerClosing && PredictedGapM < HardBumperBufferM + 0.60))
                {
                    const double ExtraYieldMps = FMath::Clamp((ClosingMps - 0.8) * 0.25, 0.0, 0.45);
                    SpeedCapMps = FMath::Min(KinematicCap, FMath::Max(4.0, ClosestAhead->SpeedMps - ExtraYieldMps));
                }
            }
        }

        // Multi-car pack anti-rear-end guard: if a separate car is directly inline ahead
        // (ClosestInlineAhead != ClosestAhead), ensure an adjacent-lane car can never mask it!
        if (ClosestInlineAhead && InlineAheadPred && InlineAheadPred->InitialBumperGapM < 36.0)
        {
            const double GapM = InlineAheadPred->InitialBumperGapM;
            const double SafeGap = FMath::Max(0.0, GapM - HardBumperBufferM);
            double InlineCap = 0.0;
            if (GapM <= HardBumperBufferM)
            {
                InlineCap = FMath::Max(4.0, ClosestInlineAhead->SpeedMps - 2.6 * (HardBumperBufferM - GapM) - 0.8);
            }
            else if (ClosestInlineAhead->AccelMps2 < -1.0)
            {
                const double Acc = FMath::Clamp(ClosestInlineAhead->AccelMps2, -16.0, 0.0);
                const double EgoMaxB = ((AbsUpcomingK > 0.005) ? 11.5 : 15.2) * DirtyAirDownforceScale;
                const double Excess = FMath::Clamp(EgoMaxB + Acc, 0.15, 5.5);
                InlineCap = ClosestInlineAhead->SpeedMps + FMath::Sqrt(2.0 * Excess * SafeGap);
            }
            else
            {
                InlineCap = FMath::Sqrt(FMath::Max(0.0, ClosestInlineAhead->SpeedMps * ClosestInlineAhead->SpeedMps
                    + 2.0 * FollowBrakeDecelStraightMps2 * SafeGap));
            }
            if (InlineCap > 0.0 && Ego.SpeedMps > InlineCap && (SpeedCapMps <= 0.0 || InlineCap < SpeedCapMps))
            {
                SpeedCapMps = InlineCap;
            }
        }

        if (PassSign != 0)
        {
            // Multi-car pack guard: even when pulling parallel past ClosestAhead, ensure NO other car
            // ahead in our chosen passing lane is close and braking!
            const double PassTrackLat = FMath::Clamp((PassSign > 0) ? RightLaneLat : LeftLaneLat, -SafeHalfW, SafeHalfW);
            for (int32 NIdx = 0; NIdx < SpatialField.NumNeighbors; ++NIdx)
            {
                const TourAI::FNeighborPrediction& Nb = SpatialField.Neighbors[NIdx];
                if (Nb.CarIndex == ClosestAhead->CarIndex || Nb.InitialDsM <= 0.0 || Nb.InitialBumperGapM >= 36.0) continue;
                const FCarTrackState* OtherAhead = FindCarByIndex(AllCars, Nb.CarIndex);
                if (!OtherAhead) continue;
                const double CombW = Ego.HalfWidthM + OtherAhead->HalfWidthM;
                const double DnToPassLane = FMath::Abs(OtherAhead->LateralM - PassTrackLat);
                const double DnToEgo = FMath::Abs(OtherAhead->LateralM - Ego.LateralM);
                if (DnToPassLane < CombW + 0.65 || DnToEgo < CombW + 0.55)
                {
                    const double GapM = Nb.InitialBumperGapM;
                    const double SafeGap = FMath::Max(0.0, GapM - HardBumperBufferM);
                    double OtherCap = 0.0;
                    if (GapM <= HardBumperBufferM)
                    {
                        OtherCap = FMath::Max(4.0, OtherAhead->SpeedMps - 2.6 * (HardBumperBufferM - GapM) - 0.8);
                    }
                    else if (OtherAhead->AccelMps2 < -1.0)
                    {
                        const double Acc = FMath::Clamp(OtherAhead->AccelMps2, -16.0, 0.0);
                        const double EgoMaxB = ((AbsUpcomingK > 0.005) ? 11.5 : 15.2) * DirtyAirDownforceScale;
                        const double Excess = FMath::Clamp(EgoMaxB + Acc, 0.15, 5.5);
                        OtherCap = OtherAhead->SpeedMps + FMath::Sqrt(2.0 * Excess * SafeGap);
                    }
                    else
                    {
                        OtherCap = FMath::Sqrt(FMath::Max(0.0, OtherAhead->SpeedMps * OtherAhead->SpeedMps
                            + 2.0 * FollowBrakeDecelStraightMps2 * SafeGap));
                    }
                    if (OtherCap > 0.0 && Ego.SpeedMps > OtherCap && (SpeedCapMps <= 0.0 || OtherCap < SpeedCapMps))
                    {
                        SpeedCapMps = OtherCap;
                    }
                }
            }
            const bool bIsInsideOfNextCorner = (UpcomingSignedCurvatureInvM * PassSign) > 0.0 && AbsUpcomingK > 0.0020;
            const TourAI::EManeuverType PassManeuver = bAheadBraking
                ? (bIsInsideOfNextCorner ? TourAI::EManeuverType::InsideLateBrakeDive : TourAI::EManeuverType::OutsideSweepMomentum)
                : (ComputedAeroDraft >= 0.14 ? TourAI::EManeuverType::SlipstreamLatePullInside
                    : (bIsInsideOfNextCorner ? TourAI::EManeuverType::InsideLateBrakeDive : TourAI::EManeuverType::OutsideSweepMomentum));
            FinalizeTargetTrackLateral(PassTrackLat, 3.0, ERacecraftState::Overtaking, PassManeuver,
                SpeedCapMps, ClosestAhead->CarIndex, false, SpeedCapMps > 0.0, ClosestAhead->AccelMps2, GapErr);
            return Out;
        }

        if (bStillInline && (SpeedCapMps > 0.0 || BestAheadGapM < DesiredFollowGapM * 1.4))
        {
            // FIA "no moving under braking" rejoin discipline: hold lane smoothly if braking with a
            // rear rival within 22 m behind so we never chop across its nose.
            double FollowTargetLat = PlannedLineLateralM;
            double FollowBlendRate = 2.0;
            if (ClosestBehind && BestBehindGapM < 22.0
                && (Ego.AccelMps2 < -2.2 || bAheadBraking)
                && FMath::Abs(InOutMemory.LastDesiredOffsetM) > 0.35)
            {
                const bool bMovingTowardBehind =
                    (PlannedLineLateralM - Ego.LateralM) * (ClosestBehind->LateralM - Ego.LateralM) > 0.0;
                if (bMovingTowardBehind)
                {
                    FollowTargetLat = FMath::Clamp(Ego.LateralM, -SafeHalfW, SafeHalfW);
                    FollowBlendRate = 0.0;
                }
            }
            FinalizeTargetTrackLateral(FollowTargetLat, FMath::Max(0.25, FollowBlendRate),
                SpeedCapMps > 0.0 ? ERacecraftState::Yielding : ERacecraftState::Drafting,
                SpeedCapMps > 0.0 ? TourAI::EManeuverType::StrategicYield : TourAI::EManeuverType::Drafting,
                SpeedCapMps, ClosestAhead->CarIndex, false, SpeedCapMps > 0.0, ClosestAhead->AccelMps2, GapErr);
            return Out;
        }
    }

    // 3. Third priority: SAFE REJOIN GUARD strictly after completing an overtake on ClosestBehind,
    //    followed by FIA-compliant single-move defense with hard ZERO-MOVING-UNDER-BRAKING lock.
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
            const double HoldTrackLat = FMath::Clamp(PlannedLineLateralM + InOutMemory.LastDesiredOffsetM, -SafeHalfW, SafeHalfW);
            FinalizeTargetTrackLateral(HoldTrackLat, 1.2, ERacecraftState::Overtaking,
                TourAI::EManeuverType::SafeRejoin, 0.0, ClosestBehind->CarIndex, false);
            return Out;
        }
    }

    // FIA Zero-Moving-Under-Braking hard lock & single defensive move discipline:
    // Never initiate or shift a defensive move when braking (Accel < -1.2 m/s^2) or when
    // a rear-quarter car is already close (< 8.5 m).
    const bool bBlockedAheadForDefend = ClosestAhead && (BestAheadGapM < 28.0)
        && (ClosestAhead->AccelMps2 < -0.5 || Ego.SpeedMps > ClosestAhead->SpeedMps + 1.0);
    const bool bRearQuarterThreat = (SpatialField.ClosestRearLeftIdx != INDEX_NONE
        && SpatialField.Neighbors[SpatialField.ClosestRearLeftIdx].InitialBumperGapM < 8.5)
        || (SpatialField.ClosestRearRightIdx != INDEX_NONE
            && SpatialField.Neighbors[SpatialField.ClosestRearRightIdx].InitialBumperGapM < 8.5);
    const bool bBrakingHardLock = (Ego.AccelMps2 < -1.2);
    if (bBrakingHardLock || !ClosestBehind || BestBehindGapM < 8.5 || bRearQuarterThreat
        || bBlockedAheadForDefend || AbsUpcomingKGlobal > 0.0055)
    {
        InOutMemory.DefendHoldTimerS = 0.0;
    }

    if (ClosestBehind && !bBrakingHardLock && !bRearQuarterThreat && !bBlockedAheadForDefend
        && BestBehindGapM >= 8.5 && BestBehindGapM < 30.0 && Ego.AccelMps2 > -0.8)
    {
        const double BehindDs = BestBehindGapM + Ego.HalfLengthM + ClosestBehind->HalfLengthM;
        const double BehindPhaseS = FMath::Clamp(BehindDs / FMath::Max(ClosestBehind->SpeedMps, 12.0), 0.0, 0.45);
        const double EgoAccelClamped = FMath::Clamp(Ego.AccelMps2, -16.0, 10.0);
        const double TrueChallengerClosingMps = (ClosestBehind->SpeedMps - Ego.SpeedMps) + EgoAccelClamped * BehindPhaseS;
        const bool bCanUseSingleMove = (InOutMemory.DefendMovesUsedThisStraight == 0) || (InOutMemory.DefendHoldTimerS > 0.0);
        const bool bShouldDefend = bCanUseSingleMove
            && (ClosestBehind->SpeedMps - Ego.SpeedMps > 1.0)
            && (TrueChallengerClosingMps > 0.85)
            && (AbsUpcomingKGlobal < 0.0055);

        if (bShouldDefend || InOutMemory.DefendHoldTimerS > 0.0)
        {
            if (InOutMemory.DefendHoldTimerS <= 0.0)
            {
                // Defend toward the inside of the upcoming corner (or cover challenger's inside side on straight).
                double CornerInsideSign = 0.0;
                if (AbsUpcomingKGlobal > 0.0012)
                {
                    CornerInsideSign = (UpcomingSignedCurvatureInvM > 0.0) ? 1.0 : -1.0;
                }
                else if (LocalPreview.HasSamples())
                {
                    double RV = 0.0, RK = 0.0, RLat = 0.0, RHw = 7.2, RAcc = 0.0;
                    for (double LookM : { 120.0, 200.0, 280.0 })
                    {
                        TourAI::FTourAISpatialField::SampleTrackPreview(LocalPreview, Ego.StationM + LookM, RV, RK, RLat, RHw, RAcc);
                        if (FMath::Abs(RK) > 0.0025)
                        {
                            CornerInsideSign = (RK > 0.0) ? 1.0 : -1.0;
                            break;
                        }
                    }
                }
                if (CornerInsideSign != 0.0)
                {
                    InOutMemory.DefendShiftM = CornerInsideSign * (0.90 + Personality.DefenseAssertiveness * 0.70);
                    InOutMemory.DefendHoldTimerS = 1.6;
                    InOutMemory.DefendMovesUsedThisStraight = 1;
                }
            }
            if (InOutMemory.DefendHoldTimerS > 0.0)
            {
                const double TargetLat = FMath::Clamp(PlannedLineLateralM + InOutMemory.DefendShiftM, -SafeHalfW, SafeHalfW);
                FinalizeTargetTrackLateral(TargetLat, 1.8, ERacecraftState::Defending,
                    TourAI::EManeuverType::ProactiveOneMoveInside, 0.0, ClosestBehind->CarIndex, false);
                return Out;
            }
        }
    }

    // 4. Free air: smoothly return onto optimal personality racing line (retaining realistic <= 70 m AeroDraft).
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
