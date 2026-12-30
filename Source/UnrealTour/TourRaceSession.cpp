#include "TourRaceSession.h"
#include "TourSettings.h"
#include "Menu/TourLocalization.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "AI/TourAISpatialField.h"
#include "AI/TourAILateralSafety.h"
#include "AI/TourAITacticalPlanner.h"
#include "AI/TourAIManeuverEngine.h"
#include "Vehicle/TourVehicleRegistry.h"
#include "Vehicle/Physics/TourAero.h"

namespace TourRace
{
namespace RaceSessionDetail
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

    // Wave B Smart 8-Car AI Grid Diversity Curator:
    // 1. Strict No-Clone Rule: numbered race liveries with bUniqueOnGrid == true (#83, #80, #3, #46, #70)
    //    are NEVER duplicated anywhere on the grid (player or AI).
    // 2. Grid-Wide Hue Balance: tracks HueBucket counts across ALL cars on the grid so mixed GT3 and
    //    one-make SU7 grids look vivid, balanced, and broadcast-authentic without random ugly tinting.
    struct FGridPaintCurator
    {
        TSet<FString> UsedUniqueLiveries;
        TMap<FString, TSet<int32>> UsedByModel;
        TMap<uint8, int32> HueBucketCounts;

        void RecordUsed(const TourMenu::FVehicleEntry& Vehicle, int32 PaintIdx)
        {
            if (Vehicle.Paints.IsEmpty()) return;
            const int32 SafeIdx = TourMenu::WrapIndex(PaintIdx, Vehicle.Paints.Num());
            const TourMenu::FPaintVariant& Paint = Vehicle.Paint(SafeIdx);
            UsedByModel.FindOrAdd(Vehicle.Id).Add(SafeIdx);
            if (Paint.bUniqueOnGrid)
            {
                UsedUniqueLiveries.Add(FString::Printf(TEXT("%s::%s"), *Vehicle.Id, *Paint.Id));
            }
            HueBucketCounts.FindOrAdd(Paint.HueBucket) += 1;
        }

        int32 PickDistinctPaintIndex(const TourMenu::FVehicleEntry& Vehicle, int32 AiOrdinal, int32 AvoidIndex)
        {
            const int32 Count = Vehicle.Paints.Num();
            if (Count <= 1)
            {
                RecordUsed(Vehicle, 0);
                return 0;
            }

            TArray<int32> Order;
            if (const TourVehicleRegistry::FVehicleEntry* Reg = TourVehicleRegistry::Find(Vehicle.RegistryId))
            {
                for (const FString& Id : Reg->PreferredAiPaintOrder)
                {
                    const int32 Idx = FindPaintIndex(Vehicle, Id);
                    if (!Order.Contains(Idx)) Order.Add(Idx);
                }
            }
            for (int32 I = 0; I < Count; ++I)
            {
                if (!Order.Contains(I)) Order.Add(I);
            }

            const TSet<int32>* ModelUsed = UsedByModel.Find(Vehicle.Id);
            const int32 OrderNum = Order.Num();
            int32 BestIdx = INDEX_NONE;
            int32 BestScore = MAX_int32;

            for (int32 Step = 0; Step < OrderNum; ++Step)
            {
                const int32 Idx = Order[(Step + AiOrdinal) % OrderNum];
                const TourMenu::FPaintVariant& Cand = Vehicle.Paint(Idx);
                const FString UniqueKey = FString::Printf(TEXT("%s::%s"), *Vehicle.Id, *Cand.Id);

                if (Cand.bUniqueOnGrid && UsedUniqueLiveries.Contains(UniqueKey))
                {
                    continue;
                }

                const bool bSameAsAvoid = (Idx == AvoidIndex);
                const bool bAlreadyUsedByModel = ModelUsed && ModelUsed->Contains(Idx);
                const int32 HueUses = HueBucketCounts.FindRef(Cand.HueBucket);
                const int32 NeutralPenalty = (Cand.HueBucket == 0 && HueUses >= 1) ? 150 : 0;

                const int32 Score =
                    (bSameAsAvoid ? 100000 : 0) +
                    (bAlreadyUsedByModel ? 10000 : 0) +
                    (HueUses * 200) +
                    NeutralPenalty +
                    Step;

                if (Score < BestScore)
                {
                    BestScore = Score;
                    BestIdx = Idx;
                }
            }

            if (BestIdx == INDEX_NONE)
            {
                BestIdx = (AvoidIndex == 0 && Count > 1) ? 1 : 0;
            }
            RecordUsed(Vehicle, BestIdx);
            return BestIdx;
        }
    };

    // Build an ordered list of GT3 vehicles starting with SelectedVehicle for mixed-GT3 multi-car grids.
    TArray<const TourMenu::FVehicleEntry*> BuildClassGridPool(const TourMenu::FVehicleEntry& SelectedVehicle, bool bAllowMixedGt3)
    {
        TArray<const TourMenu::FVehicleEntry*> Pool;
        Pool.Add(&SelectedVehicle);
        if (!bAllowMixedGt3 || SelectedVehicle.VehicleClass != ETourVehicleClass::Gt3)
            return Pool;

        for (const TourMenu::FVehicleEntry& Entry : TourMenu::Vehicles())
        {
            if (Entry.VehicleClass == ETourVehicleClass::Gt3 &&
                !Entry.Id.Equals(SelectedVehicle.Id, ESearchCase::IgnoreCase))
            {
                Pool.Add(&Entry);
            }
        }
        return Pool;
    }

    struct FAiDriverPreset
    {
        int32 RacingNumber;
        const TCHAR* DisplayName;
        const TCHAR* DisplayNameZh;
        const TCHAR* ShortCode;
        const TCHAR* ShortCodeZh;
        TourDrive::EAIPersonality Personality;
        TourAI::EDriverArchetype Archetype;
    };

    const FAiDriverPreset& AiPreset(int32 AiOrdinal)
    {
        // 8 distinct international GT3 driver identities paired cleanly with the interleaved
        // Wave 3 DefaultGridArchetype order (8 unique racing numbers, 8 unique first initials,
        // 8 unique 3-letter broadcast codes S/C/W/V/M/L/Z/B, and 8 crisp 2-char zh-CN names).
        static constexpr FAiDriverPreset Presets[TourRace::AiSlotCount] = {
            {27, TEXT("#27 H. Sato"),   TEXT("#27 \u4F50\u85E4"), TEXT("SAT"), TEXT("\u4F50\u85E4"), TourDrive::EAIPersonality::PrecisionPace, TourAI::EDriverArchetype::TireWhisperer},
            {83, TEXT("#83 L. Conti"),  TEXT("#83 \u5B54\u8482"), TEXT("CON"), TEXT("\u5B54\u8482"), TourDrive::EAIPersonality::ApexHunter,    TourAI::EDriverArchetype::SwitchbackArtist},
            {44, TEXT("#44 K. Weber"),  TEXT("#44 \u97E6\u4F2F"), TEXT("WEB"), TEXT("\u97E6\u4F2F"), TourDrive::EAIPersonality::PrecisionPace, TourAI::EDriverArchetype::PrecisionPace},
            {99, TEXT("#99 D. Vance"),  TEXT("#99 \u4E07\u65AF"), TEXT("VAN"), TEXT("\u4E07\u65AF"), TourDrive::EAIPersonality::PrecisionPace, TourAI::EDriverArchetype::DefensiveWall},
            {16, TEXT("#16 C. Moreau"), TEXT("#16 \u83AB\u7F57"), TEXT("MOR"), TEXT("\u83AB\u7F57"), TourDrive::EAIPersonality::Balanced,      TourAI::EDriverArchetype::Balanced},
            {11, TEXT("#11 T. Lund"),   TEXT("#11 \u9686\u5FB7"), TEXT("LUN"), TEXT("\u9686\u5FB7"), TourDrive::EAIPersonality::ApexHunter,    TourAI::EDriverArchetype::ApexHunter},
            { 7, TEXT("#07 X. Zhao"),   TEXT("#07 \u8D75\u8F69"), TEXT("ZHA"), TEXT("\u8D75\u8F69"), TourDrive::EAIPersonality::ApexHunter,    TourAI::EDriverArchetype::QualifyingCharger},
            {55, TEXT("#55 R. Bento"),  TEXT("#55 \u672C\u6258"), TEXT("BEN"), TEXT("\u672C\u6258"), TourDrive::EAIPersonality::Balanced,      TourAI::EDriverArchetype::Opportunist},
        };
        return Presets[TourMenu::WrapIndex(AiOrdinal, UE_ARRAY_COUNT(Presets))];
    }

    void UpdateAndGetRivalMotion(TourRace::FRacecraftMemory& Mem, int32 CarIndex, double LateralM,
        double RawAccelMps2, bool bInputHasFilteredAccel, double InputFilteredAccelMps2, double SafeDt,
        double& OutLatVelMps, double& OutFilteredAccelMps2)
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

        const double InitAccel = bInputHasFilteredAccel ? InputFilteredAccelMps2 : RawAccelMps2;
        if (SlotIdx == INDEX_NONE)
        {
            SlotIdx = (FreeIdx != INDEX_NONE) ? FreeIdx : OldestIdx;
            Mem.RivalMotion[SlotIdx].CarIndex = CarIndex;
            Mem.RivalMotion[SlotIdx].PrevLateralM = LateralM;
            Mem.RivalMotion[SlotIdx].LateralVelMps = 0.0;
            Mem.RivalMotion[SlotIdx].FilteredAccelMps2 = InitAccel;
            Mem.RivalMotion[SlotIdx].bHasFilteredAccel = true;
            Mem.RivalMotion[SlotIdx].LastTickStamp = Mem.TickCounter;
            OutLatVelMps = 0.0;
            OutFilteredAccelMps2 = InitAccel;
            return;
        }

        auto& Tracked = Mem.RivalMotion[SlotIdx];
        const double RawVel = FMath::Clamp((LateralM - Tracked.PrevLateralM) / SafeDt, -4.5, 4.5);
        const double VelAlpha = FMath::Clamp(SafeDt / (0.18 + SafeDt), 0.0, 1.0);
        Tracked.LateralVelMps = FMath::Lerp(Tracked.LateralVelMps, RawVel, VelAlpha);
        Tracked.PrevLateralM = LateralM;

        if (bInputHasFilteredAccel)
        {
            Tracked.FilteredAccelMps2 = InputFilteredAccelMps2;
            Tracked.bHasFilteredAccel = true;
        }
        else if (!Tracked.bHasFilteredAccel)
        {
            Tracked.FilteredAccelMps2 = RawAccelMps2;
            Tracked.bHasFilteredAccel = true;
        }
        else
        {
            // Pillar 1: Asymmetric LPF (tau = 0.045 s braking onset, 0.085 s release/steady) when caller
            // supplies raw AccelMps2, suppressing single-tick noise while preserving fast braking onset.
            const double TauS = (RawAccelMps2 < Tracked.FilteredAccelMps2 - 1.5) ? 0.045 : 0.085;
            const double AccAlpha = FMath::Clamp(SafeDt / (TauS + SafeDt), 0.0, 1.0);
            Tracked.FilteredAccelMps2 = FMath::Lerp(Tracked.FilteredAccelMps2, RawAccelMps2, AccAlpha);
        }
        Tracked.LastTickStamp = Mem.TickCounter;
        OutLatVelMps = Tracked.LateralVelMps;
        OutFilteredAccelMps2 = Tracked.FilteredAccelMps2;
    }

    ERacecraftState MapManeuverToLegacyState(TourAI::EManeuverType Maneuver, bool bSideBySide)
    {
        if (bSideBySide || Maneuver == TourAI::EManeuverType::SustainedSideBySide)
            return ERacecraftState::SideBySide;
        switch (Maneuver)
        {
        case TourAI::EManeuverType::SlipstreamLatePullInside:
        case TourAI::EManeuverType::InsideLateBrakeDive:
        case TourAI::EManeuverType::OutsideSweepMomentum:
        case TourAI::EManeuverType::OverUnderCutback:
        case TourAI::EManeuverType::DummyFeint:
        case TourAI::EManeuverType::SafeRejoin:
            return ERacecraftState::Overtaking;
        case TourAI::EManeuverType::ProactiveOneMoveInside:
        case TourAI::EManeuverType::MidTrackSqueeze:
        case TourAI::EManeuverType::ExitProtectionDefense:
        case TourAI::EManeuverType::MultiCarMirrorManagement:
            return ERacecraftState::Defending;
        case TourAI::EManeuverType::StrategicYield:
            return ERacecraftState::Yielding;
        case TourAI::EManeuverType::Drafting:
        case TourAI::EManeuverType::DirtyAirEscape:
            return ERacecraftState::Drafting;
        case TourAI::EManeuverType::Clear:
        default:
            return ERacecraftState::FreeAir;
        }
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

const TCHAR* AiSlotDisplayName(int32 AiOrdinal)
{
    return RaceSessionDetail::AiPreset(AiOrdinal).DisplayName;
}

const TCHAR* AiSlotDisplayNameZh(int32 AiOrdinal)
{
    return RaceSessionDetail::AiPreset(AiOrdinal).DisplayNameZh;
}

const TCHAR* AiSlotShortCode(int32 AiOrdinal)
{
    return RaceSessionDetail::AiPreset(AiOrdinal).ShortCode;
}

const TCHAR* AiSlotShortCodeZh(int32 AiOrdinal)
{
    return RaceSessionDetail::AiPreset(AiOrdinal).ShortCodeZh;
}

int32 AiSlotRacingNumber(int32 AiOrdinal)
{
    return RaceSessionDetail::AiPreset(AiOrdinal).RacingNumber;
}

FString AiSlotLocalizedDisplayName(int32 AiOrdinal)
{
    const RaceSessionDetail::FAiDriverPreset& Preset = RaceSessionDetail::AiPreset(AiOrdinal);
    return FString(TourLoc::Pick(Preset.DisplayName, Preset.DisplayNameZh));
}

FString AiSlotLocalizedShortCode(int32 AiOrdinal)
{
    const RaceSessionDetail::FAiDriverPreset& Preset = RaceSessionDetail::AiPreset(AiOrdinal);
    return FString(TourLoc::Pick(Preset.ShortCode, Preset.ShortCodeZh));
}

FString ResolveLocalizedAiDisplayName(const FString& DisplayName)
{
    const FString Trimmed = DisplayName.TrimStartAndEnd();
    if (Trimmed.IsEmpty())
    {
        return FString();
    }
    const bool bZh = TourLoc::IsChinese();
    for (int32 I = 0; I < AiSlotCount; ++I)
    {
        const RaceSessionDetail::FAiDriverPreset& Preset = RaceSessionDetail::AiPreset(I);
        if (Trimmed.Equals(Preset.DisplayName, ESearchCase::IgnoreCase) ||
            Trimmed.Equals(Preset.DisplayNameZh, ESearchCase::CaseSensitive))
        {
            return FString(bZh ? Preset.DisplayNameZh : Preset.DisplayName);
        }
    }
    return Trimmed;
}

FString FormatAiSlotDisplayName(int32 AiOrdinal, TourAI::EDriverArchetype /*EffectiveArchetype*/, bool /*bIsDefault*/)
{
    // Driver identity is decoupled from personality preset (Bot Item 325): reassigning
    // a slot's archetype or custom DNA preserves the racer's authentic name and number.
    return FString(RaceSessionDetail::AiPreset(AiOrdinal).DisplayName);
}

TArray<FGridSlotSpec> BuildGrid(const TourMenu::FMenuState& MenuState,
    const FString& CliGridSpec,
    const TourCircuit::FTourCircuitSurvey* Survey,
    const TourSettings::FTourSettings* Settings)
{
    TArray<FGridSlotSpec> Slots;
    const TourMenu::FVehicleEntry& SelectedVehicle = TourMenu::GetVehicle(MenuState);
    const TourMenu::FPaintVariant& SelectedPaint = TourMenu::GetPaint(MenuState);
    const int32 SelectedPaintIdx = RaceSessionDetail::FindPaintIndex(SelectedVehicle, SelectedPaint.Id);
    const TSharedRef<const TourCircuit::FTourCircuitSurvey> FallbackSurvey =
        TourTrackRegistry::GetSurvey(TourMenu::GetTrack(MenuState).CircuitId);
    const TourCircuit::FTourCircuitSurvey& ActiveSurvey = Survey ? *Survey : FallbackSurvey.Get();

    auto ResolveFrontNoseCm = [&](const FString& MenuVehicleId) -> double
    {
        const TourMenu::FVehicleEntry& MenuVeh = RaceSessionDetail::ResolveMenuVehicle(MenuVehicleId, MenuState);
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

    TArray<FString> CustomTokens;
    if (!CliGridSpec.IsEmpty())
        CliGridSpec.ParseIntoArray(CustomTokens, TEXT(","), true);

    auto ApplyCustomToken = [&](FDriverIdentity& Id, int32 TokenIdx)
    {
        if (!CustomTokens.IsValidIndex(TokenIdx)) return;
        TArray<FString> Parts;
        CustomTokens[TokenIdx].TrimStartAndEnd().ParseIntoArray(Parts, TEXT(":"), false);
        const TourMenu::FVehicleEntry& Veh = RaceSessionDetail::ResolveMenuVehicle(Parts.Num() >= 1 ? Parts[0] : FString(), MenuState);
        Id.VehicleId = Veh.Id;
        if (Parts.Num() >= 2 && !Parts[1].IsEmpty())
        {
            const TourMenu::FPaintVariant& Paint = RaceSessionDetail::ResolveMenuPaint(Veh, Parts[1], 0);
            Id.PaintId = Paint.Id;
            Id.AccentColor = Paint.Color;
        }
        if (Parts.Num() >= 3 && !Parts[2].IsEmpty())
        {
            TourAI::EDriverArchetype ParsedArch = Id.Archetype;
            if (TourAI::FDriverDNA::ParseArchetype(Parts[2], ParsedArch))
            {
                Id.Archetype = ParsedArch;
                Id.DriverDNA = TourAI::FDriverDNA::ForArchetype(ParsedArch);
                Id.bCustomDriverDNA = false;
                Id.Personality = TourDrive::EAIPersonality(TourAI::FDriverDNA::ToLegacyPersonality(ParsedArch));
            }
            else
            {
                TourDrive::EAIPersonality Parsed = Id.Personality;
                if (TourDrive::ParsePersonality(Parts[2], Parsed))
                {
                    Id.Personality = Parsed;
                    Id.Archetype = TourAI::FDriverDNA::FromLegacyPersonality(uint8(Parsed));
                    Id.DriverDNA = TourAI::FDriverDNA::ForArchetype(Id.Archetype);
                    Id.bCustomDriverDNA = false;
                }
            }
        }
    };

    auto ApplySettingsPersonality = [&](FDriverIdentity& Id, int32 AiSlotIdx)
    {
        if (!Settings || Settings->IsAiSlotDefaultPersonality(AiSlotIdx)) return;
        const TourAI::EDriverArchetype EffectiveArch = Settings->GetEffectiveAiArchetype(AiSlotIdx);
        const bool bCustomDna = Settings->IsAiSlotCustomPersonality(AiSlotIdx);
        Id.Archetype = EffectiveArch;
        Id.DriverDNA = Settings->GetEffectiveAiDriverDNA(AiSlotIdx);
        Id.bCustomDriverDNA = bCustomDna;
        Id.Personality = TourDrive::EAIPersonality(TourAI::FDriverDNA::ToLegacyPersonality(EffectiveArch));
    };

    const bool bOneMakeCli = FParse::Param(FCommandLine::Get(), TEXT("TourOneMake"));
    const bool bAllowMixedGt3 = CliGridSpec.IsEmpty() && !bOneMakeCli;
    const bool bUseCustomAiLineup = MenuState.bUseCustomAILineup && CliGridSpec.IsEmpty() && !bOneMakeCli;
    const TArray<const TourMenu::FVehicleEntry*> GridVehiclePool =
        RaceSessionDetail::BuildClassGridPool(SelectedVehicle, bAllowMixedGt3);
    auto ResolveAiVehicle = [&](int32 AiSlotIdx, const TourMenu::FVehicleEntry& DefaultVeh) -> const TourMenu::FVehicleEntry&
    {
        if (!bUseCustomAiLineup) return DefaultVeh;
        const ETourVehicleId CustomModel = TourMenu::ResolveAIVehicleSlot(MenuState, AiSlotIdx);
        const TourVehicleRegistry::FVehicleEntry& Reg = TourVehicleRegistry::ByKind(CustomModel);
        for (const TourMenu::FVehicleEntry& Entry : TourMenu::Vehicles())
        {
            if (Entry.RegistryId.Equals(Reg.Id, ESearchCase::IgnoreCase))
            {
                return Entry;
            }
        }
        return DefaultVeh;
    };
    TMap<FString, int32> PerVehicleOrdinal;
    RaceSessionDetail::FGridPaintCurator PaintCurator;
    const int32 AiCount = TourMenu::EffectiveAICount(MenuState);

    if (MenuState.RaceMode == TourMenu::ERaceMode::Qualifying)
    {
        if (AiCount <= 0)
        {
            FGridSlotSpec Slot;
            Slot.Identity.CarIndex = 0;
            Slot.Identity.GridSlot = 0;
            Slot.Identity.DisplayName = TEXT("Player");
            Slot.Identity.DisplayNameZh = TEXT("\u73A9\u5BB6");
            Slot.Identity.ShortCode = TEXT("PLY");
            Slot.Identity.ShortCodeZh = TEXT("\u73A9\u5BB6");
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

        // Qualifying with 1 AI (P1-03): Player starts P1 (clean air, GridSlot 0, instant green),
        // 1 AI starts P2 (GridSlot 1) with staggered 4.0 s / 120 m release instead of side-by-side T1 racing.
        FGridSlotSpec PlayerSlot;
        PlayerSlot.Identity.CarIndex = 0;
        PlayerSlot.Identity.GridSlot = 0;
        PlayerSlot.Identity.DisplayName = TEXT("Player");
        PlayerSlot.Identity.DisplayNameZh = TEXT("\u73A9\u5BB6");
        PlayerSlot.Identity.ShortCode = TEXT("PLY");
        PlayerSlot.Identity.ShortCodeZh = TEXT("\u73A9\u5BB6");
        PlayerSlot.Identity.Role = ECarRole::Human;
        PlayerSlot.Identity.Personality = TourDrive::EAIPersonality::Balanced;
        PlayerSlot.Identity.VehicleId = SelectedVehicle.Id;
        PlayerSlot.Identity.PaintId = SelectedPaint.Id;
        PlayerSlot.Identity.AccentColor = SelectedPaint.Color;
        PlayerSlot.ReleaseDelayS = 0.0;
        PlaceInPaintedGridBox(PlayerSlot);
        Slots.Add(MoveTemp(PlayerSlot));
        PaintCurator.RecordUsed(SelectedVehicle, SelectedPaintIdx);

        const RaceSessionDetail::FAiDriverPreset& Preset = RaceSessionDetail::AiPreset(0);
        const TourMenu::FVehicleEntry& AiVeh = ResolveAiVehicle(0, *GridVehiclePool[1 % GridVehiclePool.Num()]);
        const int32 VehOrdinal = PerVehicleOrdinal.FindOrAdd(AiVeh.Id)++;
        const int32 AvoidPaint = AiVeh.Id.Equals(SelectedVehicle.Id, ESearchCase::IgnoreCase) ? SelectedPaintIdx : INDEX_NONE;
        const int32 PaintIdx = PaintCurator.PickDistinctPaintIndex(AiVeh, VehOrdinal, AvoidPaint);
        const TourMenu::FPaintVariant& Paint = AiVeh.Paint(PaintIdx);
        FGridSlotSpec AiSlot;
        AiSlot.Identity.CarIndex = 1;
        AiSlot.Identity.GridSlot = 1;
        AiSlot.Identity.DisplayName = Preset.DisplayName;
        AiSlot.Identity.DisplayNameZh = Preset.DisplayNameZh;
        AiSlot.Identity.ShortCode = Preset.ShortCode;
        AiSlot.Identity.ShortCodeZh = Preset.ShortCodeZh;
        AiSlot.Identity.Role = ECarRole::AI;
        AiSlot.Identity.Personality = Preset.Personality;
        AiSlot.Identity.Archetype = Preset.Archetype;
        AiSlot.Identity.DriverDNA = TourAI::FDriverDNA::ForArchetype(Preset.Archetype);
        AiSlot.Identity.VehicleId = AiVeh.Id;
        AiSlot.Identity.PaintId = Paint.Id;
        AiSlot.Identity.AccentColor = Paint.Color;
        AiSlot.ReleaseDelayS = TourAI::BlueFlagCal::QualiStaggerReleaseS;
        ApplySettingsPersonality(AiSlot.Identity, 0);
        ApplyCustomToken(AiSlot.Identity, 0);
        PlaceInPaintedGridBox(AiSlot);
        Slots.Add(MoveTemp(AiSlot));
        return Slots;
    }

    if (MenuState.RaceMode == TourMenu::ERaceMode::Race)
    {
        FGridSlotSpec PlayerSlot;
        PlayerSlot.Identity.CarIndex = 0;
        PlayerSlot.Identity.GridSlot = AiCount;
        PlayerSlot.Identity.DisplayName = TEXT("Player");
        PlayerSlot.Identity.DisplayNameZh = TEXT("\u73A9\u5BB6");
        PlayerSlot.Identity.ShortCode = TEXT("PLY");
        PlayerSlot.Identity.ShortCodeZh = TEXT("\u73A9\u5BB6");
        PlayerSlot.Identity.Role = ECarRole::Human;
        PlayerSlot.Identity.Personality = TourDrive::EAIPersonality::Balanced;
        PlayerSlot.Identity.VehicleId = SelectedVehicle.Id;
        PlayerSlot.Identity.PaintId = SelectedPaint.Id;
        PlayerSlot.Identity.AccentColor = SelectedPaint.Color;
        PlaceInPaintedGridBox(PlayerSlot);
        Slots.Add(MoveTemp(PlayerSlot));
        PaintCurator.RecordUsed(SelectedVehicle, SelectedPaintIdx);

        for (int32 I = 0; I < AiCount; ++I)
        {
            const RaceSessionDetail::FAiDriverPreset& Preset = RaceSessionDetail::AiPreset(I);
            const TourMenu::FVehicleEntry& AiVeh = ResolveAiVehicle(I, *GridVehiclePool[(I + 1) % GridVehiclePool.Num()]);
            const int32 VehOrdinal = PerVehicleOrdinal.FindOrAdd(AiVeh.Id)++;
            const int32 AvoidPaint = AiVeh.Id.Equals(SelectedVehicle.Id, ESearchCase::IgnoreCase) ? SelectedPaintIdx : INDEX_NONE;
            const int32 PaintIdx = PaintCurator.PickDistinctPaintIndex(AiVeh, VehOrdinal, AvoidPaint);
            const TourMenu::FPaintVariant& Paint = AiVeh.Paint(PaintIdx);
            FGridSlotSpec Slot;
            Slot.Identity.CarIndex = I + 1;
            Slot.Identity.GridSlot = I;
            Slot.Identity.DisplayName = Preset.DisplayName;
            Slot.Identity.DisplayNameZh = Preset.DisplayNameZh;
            Slot.Identity.ShortCode = Preset.ShortCode;
            Slot.Identity.ShortCodeZh = Preset.ShortCodeZh;
            Slot.Identity.Role = ECarRole::AI;
            Slot.Identity.Personality = Preset.Personality;
            Slot.Identity.Archetype = Preset.Archetype;
            Slot.Identity.DriverDNA = TourAI::FDriverDNA::ForArchetype(Preset.Archetype);
            Slot.Identity.VehicleId = AiVeh.Id;
            Slot.Identity.PaintId = Paint.Id;
            Slot.Identity.AccentColor = Paint.Color;
            ApplySettingsPersonality(Slot.Identity, I);
            ApplyCustomToken(Slot.Identity, I);
            PlaceInPaintedGridBox(Slot);
            Slots.Add(MoveTemp(Slot));
        }
        return Slots;
    }

    const int32 TotalCars = FMath::Clamp(CustomTokens.Num() >= 2 ? CustomTokens.Num() : AiCount, 2, TourMenu::MaxGridCars);
    for (int32 I = 0; I < TotalCars; ++I)
    {
        const RaceSessionDetail::FAiDriverPreset& Preset = RaceSessionDetail::AiPreset(I);
        const TourMenu::FVehicleEntry& AiVeh = ResolveAiVehicle(I, *GridVehiclePool[I % GridVehiclePool.Num()]);
        const int32 VehOrdinal = PerVehicleOrdinal.FindOrAdd(AiVeh.Id)++;
        const int32 PaintIdx = PaintCurator.PickDistinctPaintIndex(AiVeh, VehOrdinal, INDEX_NONE);
        const TourMenu::FPaintVariant& Paint = AiVeh.Paint(PaintIdx);
        FGridSlotSpec Slot;
        Slot.Identity.CarIndex = I;
        Slot.Identity.GridSlot = I;
        Slot.Identity.DisplayName = Preset.DisplayName;
        Slot.Identity.DisplayNameZh = Preset.DisplayNameZh;
        Slot.Identity.ShortCode = Preset.ShortCode;
        Slot.Identity.ShortCodeZh = Preset.ShortCodeZh;
        Slot.Identity.Role = ECarRole::AI;
        Slot.Identity.Personality = Preset.Personality;
        Slot.Identity.Archetype = Preset.Archetype;
        Slot.Identity.DriverDNA = TourAI::FDriverDNA::ForArchetype(Preset.Archetype);
        Slot.Identity.VehicleId = AiVeh.Id;
        Slot.Identity.PaintId = Paint.Id;
        Slot.Identity.AccentColor = Paint.Color;
        ApplySettingsPersonality(Slot.Identity, I);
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

void FLeaderTimingBuffer::RecordSample(double LeaderProgressM, double RaceElapsedS)
{
    if (!FMath::IsFinite(LeaderProgressM) || !FMath::IsFinite(RaceElapsedS) || RaceElapsedS < 0.0)
        return;

    // Auto-reset cleanly if race clock wrapped backward (e.g., session restart).
    if (bHasCurrent && RaceElapsedS < CurrentLeaderTimeS - 1.e-3)
    {
        Reset();
    }

    if (SampleCount == 0)
    {
        Samples[0] = { LeaderProgressM, RaceElapsedS };
        HeadIndex = 1;
        SampleCount = 1;
        CurrentLeaderProgressM = LeaderProgressM;
        CurrentLeaderTimeS = RaceElapsedS;
        bHasCurrent = true;
        return;
    }

    if (LeaderProgressM > CurrentLeaderProgressM)
    {
        CurrentLeaderProgressM = LeaderProgressM;
        CurrentLeaderTimeS = RaceElapsedS;
    }
    else
    {
        CurrentLeaderTimeS = FMath::Max(CurrentLeaderTimeS, RaceElapsedS);
    }

    const FLeaderTimingSample& Last = GetSample(SampleCount - 1);
    const double DProg = LeaderProgressM - Last.ProgressM;
    const double DTime = RaceElapsedS - Last.TimeS;
    if (DProg >= MinSampleProgressStepM || (DTime >= MinSampleTimeStepS && DProg >= MinProgressAdvanceM))
    {
        Samples[HeadIndex] = { LeaderProgressM, RaceElapsedS };
        HeadIndex = (HeadIndex + 1) & CapacityMask;
        if (SampleCount < Capacity)
        {
            ++SampleCount;
        }
    }
}

bool FLeaderTimingBuffer::TryLeaderTimeAtProgress(double TargetProgressM, double& OutLeaderTimeS) const
{
    if (SampleCount <= 0 || !FMath::IsFinite(TargetProgressM))
        return false;

    const FLeaderTimingSample& First = GetSample(0);
    if (TargetProgressM < First.ProgressM)
        return false;

    const FLeaderTimingSample& Last = GetSample(SampleCount - 1);
    if (TargetProgressM >= Last.ProgressM)
    {
        if (bHasCurrent && CurrentLeaderProgressM > Last.ProgressM + 1.e-6)
        {
            const double Alpha = FMath::Clamp(
                (TargetProgressM - Last.ProgressM) / (CurrentLeaderProgressM - Last.ProgressM), 0.0, 1.0);
            OutLeaderTimeS = FMath::Lerp(Last.TimeS, CurrentLeaderTimeS, Alpha);
        }
        else
        {
            OutLeaderTimeS = Last.TimeS;
        }
        return true;
    }

    int32 Lo = 0;
    int32 Hi = SampleCount - 1;
    while (Lo + 1 < Hi)
    {
        const int32 Mid = Lo + ((Hi - Lo) >> 1);
        if (GetSample(Mid).ProgressM <= TargetProgressM)
            Lo = Mid;
        else
            Hi = Mid;
    }

    const FLeaderTimingSample& A = GetSample(Lo);
    const FLeaderTimingSample& B = GetSample(Lo + 1);
    const double SpanM = FMath::Max(1.e-6, B.ProgressM - A.ProgressM);
    const double Alpha = FMath::Clamp((TargetProgressM - A.ProgressM) / SpanM, 0.0, 1.0);
    OutLeaderTimeS = FMath::Lerp(A.TimeS, B.TimeS, Alpha);
    return true;
}

double FLeaderTimingBuffer::ComputeGapSeconds(double CarProgressM, double LeaderProgressM, double RaceElapsedS,
    double LeaderSpeedMps, double CarSpeedMps) const
{
    if (CarProgressM >= LeaderProgressM - 1.e-6)
        return 0.0;

    double LeaderCrossTimeS = 0.0;
    if (TryLeaderTimeAtProgress(CarProgressM, LeaderCrossTimeS))
    {
        return FMath::Max(0.0, RaceElapsedS - LeaderCrossTimeS);
    }

    if (SampleCount <= 0)
    {
        const double RefV = FMath::Max(FallbackMinRefSpeedMps, 0.5 * (LeaderSpeedMps + CarSpeedMps));
        return FMath::Max(0.0, (LeaderProgressM - CarProgressM) / RefV);
    }

    // Continuous boundary fallback before a trailing car reaches the oldest recorded leader station:
    // - Early launch (buffer not full): use launch-straight reference speed.
    // - Lapped car behind ring tail (buffer full): use leader's average lap speed (immune to hairpin spikes).
    const FLeaderTimingSample& First = GetSample(0);
    const double DeficitM = FMath::Max(0.0, First.ProgressM - CarProgressM);
    double RefV = FMath::Max(FallbackMinRefSpeedMps, 0.5 * (LeaderSpeedMps + CarSpeedMps));
    if (SampleCount >= Capacity && bHasCurrent)
    {
        const double SpanDistM = CurrentLeaderProgressM - First.ProgressM;
        const double SpanTimeS = FMath::Max(0.1, CurrentLeaderTimeS - First.TimeS);
        RefV = FMath::Max(FallbackMinRefSpeedMps, SpanDistM / SpanTimeS);
    }
    return FMath::Max(0.0, (RaceElapsedS - First.TimeS) + DeficitM / RefV);
}

void ComputeStandings(const TArray<FCarTrackState>& States, const TArray<FDriverIdentity>& Identities,
    TArray<FCarStanding>& OutStandings, double TrackLengthM, FLeaderTimingBuffer* LeaderTiming)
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
        Entry.TotalPenaltyS = States[I].TotalPenaltyS;
        Entry.TrackLimitWarnings = States[I].TrackLimitWarnings;
        Entry.bFinishedRace = States[I].bFinishedRace;
        Entry.RawFinishTimeS = States[I].RawFinishTimeS;
        Entry.BestCleanLapS = States[I].BestCleanLapS;
        Entry.bValid = States[I].bLapValid;
        Entry.bRecovering = States[I].bRecovering;
        Entry.RacecraftState = States[I].RacecraftState;
        if (Identities.IsValidIndex(I)) Entry.Identity = Identities[I];
        if (States[I].bHasVehicleId && IsValidVehicleId(States[I].VehicleId))
        {
            Entry.VehicleId = States[I].VehicleId;
        }
        else if (const TourVehicleRegistry::FVehicleEntry* Reg = TourVehicleRegistry::Find(Entry.Identity.VehicleId))
        {
            Entry.VehicleId = Reg->Model;
        }
        else
        {
            Entry.VehicleId = ETourVehicleId::Su7Ultra;
        }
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
    const double LeaderSpeedMps = FMath::Max(FLeaderTimingBuffer::FallbackMinRefSpeedMps, OutStandings[0].SpeedKph / 3.6);

    double RaceElapsedS = 0.0;
    bool bLeaderStartHold = false;
    for (const FCarTrackState& St : States)
    {
        if (St.CarIndex == OutStandings[0].CarIndex)
        {
            RaceElapsedS = St.RaceElapsedS;
            bLeaderStartHold = St.bStartHold;
            break;
        }
    }
    if (LeaderTiming && !bLeaderStartHold)
    {
        LeaderTiming->RecordSample(LeaderProgressM, RaceElapsedS);
    }

    for (int32 RankIdx = 0; RankIdx < OutStandings.Num(); ++RankIdx)
    {
        auto& Row = OutStandings[RankIdx];
        Row.Rank = RankIdx + 1;
        Row.GapToLeaderM = FMath::Max(0.0, LeaderProgressM - Row.TotalProgressM);
        Row.LapsBehind = (TrackLengthM > 1.0)
            ? FMath::Max(0, int32(FMath::FloorToDouble(Row.GapToLeaderM / TrackLengthM)))
            : FMath::Max(0, LeaderLapCount - Row.LapCount);
        if (RankIdx == 0)
        {
            Row.GapToLeaderS = 0.0;
        }
        else if (LeaderTiming && !bLeaderStartHold)
        {
            Row.GapToLeaderS = LeaderTiming->ComputeGapSeconds(
                Row.TotalProgressM, LeaderProgressM, RaceElapsedS,
                LeaderSpeedMps, Row.SpeedKph / 3.6);
        }
        else
        {
            const double RefSpeedMps = FMath::Max(
                FLeaderTimingBuffer::FallbackMinRefSpeedMps, 0.5 * (LeaderSpeedMps + Row.SpeedKph / 3.6));
            Row.GapToLeaderS = Row.GapToLeaderM / RefSpeedMps;
        }
    }
}

void UpdateLiveRaceAwareness(
    FLiveRaceAwarenessTracker& Tracker,
    TArray<FCarStanding>& InOutStandings,
    double Dt,
    bool bGridHold,
    int32& OutNewFastestLapCarIndex,
    double& OutNewFastestLapS)
{
    OutNewFastestLapCarIndex = INDEX_NONE;
    OutNewFastestLapS = 0.0;

    if (InOutStandings.IsEmpty())
    {
        return;
    }

    int32 BestRowIdx = INDEX_NONE;
    double BestLapS = TNumericLimits<double>::Max();

    for (int32 I = 0; I < InOutStandings.Num(); ++I)
    {
        FCarStanding& Row = InOutStandings[I];
        Row.bHasFastestLap = false;
        Row.bHasGapTrend = false;
        Row.GapTrendSecPerSec = 0.0;

        if (FMath::IsFinite(Row.BestCleanLapS)
            && Row.BestCleanLapS >= FLiveRaceAwarenessTracker::MinValidLapTimeS
            && Row.BestCleanLapS < BestLapS)
        {
            BestLapS = Row.BestCleanLapS;
            BestRowIdx = I;
        }
    }

    if (BestRowIdx != INDEX_NONE)
    {
        FCarStanding& BestRow = InOutStandings[BestRowIdx];
        BestRow.bHasFastestLap = true;

        const bool bIsNewOverallBest = (Tracker.OverallFastestLapCarIndex == INDEX_NONE)
            || (BestLapS + FLiveRaceAwarenessTracker::MinImprovementEpsS < Tracker.OverallFastestLapS);
        if (bIsNewOverallBest)
        {
            Tracker.OverallFastestLapCarIndex = BestRow.CarIndex;
            Tracker.OverallFastestLapS = BestLapS;
            OutNewFastestLapCarIndex = BestRow.CarIndex;
            OutNewFastestLapS = BestLapS;
        }
    }

    if (bGridHold)
    {
        for (int32 K = 0; K < FLiveRaceAwarenessTracker::MaxCars; ++K)
        {
            Tracker.bHasPrevInterval[K] = false;
            Tracker.bHasGapTrend[K] = false;
            Tracker.DampedGapTrendSps[K] = 0.0;
        }
        return;
    }

    const int32 LeaderIdx = InOutStandings[0].CarIndex;
    if (LeaderIdx >= 0 && LeaderIdx < FLiveRaceAwarenessTracker::MaxCars)
    {
        Tracker.bHasPrevInterval[LeaderIdx] = false;
        Tracker.bHasGapTrend[LeaderIdx] = false;
        Tracker.DampedGapTrendSps[LeaderIdx] = 0.0;
    }

    const bool bStepValid = FMath::IsFinite(Dt) && Dt > 1.e-4 && Dt <= 0.25;
    const double Alpha = bStepValid ? (1.0 - FMath::Exp(-Dt / FLiveRaceAwarenessTracker::GapTrendTauS)) : 0.0;

    for (int32 I = 1; I < InOutStandings.Num(); ++I)
    {
        FCarStanding& Row = InOutStandings[I];
        const FCarStanding& Ahead = InOutStandings[I - 1];
        const int32 CarIdx = Row.CarIndex;
        if (CarIdx < 0 || CarIdx >= FLiveRaceAwarenessTracker::MaxCars)
        {
            continue;
        }

        if (Row.LapsBehind != Ahead.LapsBehind
            || !FMath::IsFinite(Row.GapToLeaderS)
            || !FMath::IsFinite(Ahead.GapToLeaderS))
        {
            Tracker.bHasPrevInterval[CarIdx] = false;
            Tracker.bHasGapTrend[CarIdx] = false;
            Tracker.DampedGapTrendSps[CarIdx] = 0.0;
            continue;
        }

        const double IntervalS = FMath::Max(0.0, Row.GapToLeaderS - Ahead.GapToLeaderS);
        if (Tracker.bHasPrevInterval[CarIdx] && Tracker.PrevAheadCarIndex[CarIdx] == Ahead.CarIndex)
        {
            if (bStepValid)
            {
                const double RawRate = FMath::Clamp(
                    (IntervalS - Tracker.PrevIntervalS[CarIdx]) / Dt,
                    -FLiveRaceAwarenessTracker::GapTrendMaxRateSps,
                    FLiveRaceAwarenessTracker::GapTrendMaxRateSps);
                Tracker.DampedGapTrendSps[CarIdx] = Tracker.bHasGapTrend[CarIdx]
                    ? FMath::Lerp(Tracker.DampedGapTrendSps[CarIdx], RawRate, Alpha)
                    : RawRate;
                Tracker.bHasGapTrend[CarIdx] = true;
            }
            if (Tracker.bHasGapTrend[CarIdx])
            {
                Row.GapTrendSecPerSec = Tracker.DampedGapTrendSps[CarIdx];
                Row.bHasGapTrend = true;
            }
        }
        else
        {
            Tracker.bHasGapTrend[CarIdx] = false;
            Tracker.DampedGapTrendSps[CarIdx] = 0.0;
        }

        Tracker.PrevIntervalS[CarIdx] = IntervalS;
        Tracker.PrevAheadCarIndex[CarIdx] = Ahead.CarIndex;
        Tracker.bHasPrevInterval[CarIdx] = true;
    }
}

void UpdateSessionBestSectors(
    FLiveRaceAwarenessTracker& Tracker,
    int32 CarIndex,
    const double (&CarBestSectorsS)[3])
{
    for (int32 S = 0; S < 3; ++S)
    {
        const double SecS = CarBestSectorsS[S];
        if (FMath::IsFinite(SecS) && SecS >= FLiveRaceAwarenessTracker::MinValidLapTimeS)
        {
            if (Tracker.SessionBestSectorS[S] < FLiveRaceAwarenessTracker::MinValidLapTimeS
                || SecS + FLiveRaceAwarenessTracker::MinImprovementEpsS < Tracker.SessionBestSectorS[S])
            {
                Tracker.SessionBestSectorS[S] = SecS;
                Tracker.SessionBestSectorCarIndex[S] = CarIndex;
            }
        }
    }
}

TArray<FCarRaceResult> ComputeFinalResults(
    const TArray<FCarFinishInput>& Inputs,
    int32 LapGoal,
    double TrackLengthM,
    double RaceElapsedS)
{
    TArray<FCarRaceResult> Results;
    if (Inputs.IsEmpty()) return Results;

    const int32 SafeLapGoal = FMath::Max(1, LapGoal);
    const double SafeTrackLengthM = FMath::Max(1.0, TrackLengthM);
    const double SafeRaceElapsedS = FMath::Max(0.1, RaceElapsedS);
    const double TargetDistM = double(SafeLapGoal) * SafeTrackLengthM;

    Results.Reserve(Inputs.Num());
    for (const FCarFinishInput& In : Inputs)
    {
        FCarRaceResult Row;
        Row.CarIndex = In.CarIndex;
        Row.CompletedLaps = In.CompletedLaps;
        Row.bIsPlayer = (In.Identity.Role == ECarRole::Human);
        Row.Identity = In.Identity;
        Row.WarningCount = FMath::Max(0, In.WarningCount);
        Row.PenaltyCount = FMath::Max(0, In.PenaltyCount);
        Row.TotalPenaltyS = FMath::Max(0.0, In.TotalPenaltyS);
        Row.BestCleanLapS = (In.BestCleanLapS > 1.0 && FMath::IsFinite(In.BestCleanLapS)) ? In.BestCleanLapS : 0.0;
        Row.bCleanRace = (Row.WarningCount == 0 && Row.PenaltyCount == 0 && Row.TotalPenaltyS <= 1.e-6);

        if (IsValidVehicleId(In.VehicleId))
        {
            Row.VehicleId = In.VehicleId;
        }
        else if (const TourVehicleRegistry::FVehicleEntry* Reg = TourVehicleRegistry::Find(In.Identity.VehicleId))
        {
            Row.VehicleId = Reg->Model;
        }
        else
        {
            Row.VehicleId = ETourVehicleId::Su7Ultra;
        }

        const TourVehicleRegistry::FVehicleEntry& Spec = TourVehicleRegistry::GetVehicleSpec(Row.VehicleId);
        Row.HudShortTag = Spec.HudShortTag;
        Row.HudModelName = Spec.HudModelLabel;
        Row.HudAccentColor = Spec.HudAccentColor;

        if (In.bFinished && In.RawFinishTimeS > 0.0 && FMath::IsFinite(In.RawFinishTimeS))
        {
            Row.bFinishedOnTrack = true;
            Row.bProjected = false;
            Row.RawFinishTimeS = In.RawFinishTimeS;
            Row.LapsDown = 0;
        }
        else
        {
            Row.bFinishedOnTrack = false;
            Row.bProjected = true;
            const double ClampedProgressM = FMath::IsFinite(In.TotalProgressM) ? FMath::Max(0.0, In.TotalProgressM) : 0.0;
            const double RemainingM = FMath::Max(0.0, TargetDistM - ClampedProgressM);
            const double PaceFromBestMps = (Row.BestCleanLapS > 1.0)
                ? (SafeTrackLengthM / Row.BestCleanLapS)
                : 0.0;
            const double PaceFromAvgMps = ClampedProgressM / FMath::Max(1.0, SafeRaceElapsedS);
            const double PaceMps = FMath::Max(MinProjectedPaceMps, PaceFromBestMps > 1.0 ? PaceFromBestMps : PaceFromAvgMps);
            Row.RawFinishTimeS = SafeRaceElapsedS + RemainingM / PaceMps;
            Row.LapsDown = (RemainingM >= SafeTrackLengthM)
                ? int32(FMath::FloorToDouble(RemainingM / SafeTrackLengthM))
                : 0;
        }

        Row.AdjustedTotalTimeS = Row.RawFinishTimeS + Row.TotalPenaltyS;
        Results.Add(MoveTemp(Row));
    }

    // Assign physical track finish order (before time penalties).
    TArray<int32> TrackOrderIndices;
    TrackOrderIndices.Reserve(Results.Num());
    for (int32 I = 0; I < Results.Num(); ++I) TrackOrderIndices.Add(I);
    TrackOrderIndices.Sort([&Results](int32 A, int32 B)
    {
        if (!FMath::IsNearlyEqual(Results[A].RawFinishTimeS, Results[B].RawFinishTimeS, 1.e-4))
            return Results[A].RawFinishTimeS < Results[B].RawFinishTimeS;
        return Results[A].Identity.GridSlot < Results[B].Identity.GridSlot;
    });
    for (int32 Ord = 0; Ord < TrackOrderIndices.Num(); ++Ord)
    {
        Results[TrackOrderIndices[Ord]].TrackFinishOrder = Ord + 1;
    }

    // Final classification sorted by AdjustedTotalTimeS ascending (tie-break: RawFinishTimeS, GridSlot).
    Results.Sort([](const FCarRaceResult& A, const FCarRaceResult& B)
    {
        if (!FMath::IsNearlyEqual(A.AdjustedTotalTimeS, B.AdjustedTotalTimeS, 1.e-4))
            return A.AdjustedTotalTimeS < B.AdjustedTotalTimeS;
        if (!FMath::IsNearlyEqual(A.RawFinishTimeS, B.RawFinishTimeS, 1.e-4))
            return A.RawFinishTimeS < B.RawFinishTimeS;
        return A.Identity.GridSlot < B.Identity.GridSlot;
    });

    const double WinnerAdjustedS = Results[0].AdjustedTotalTimeS;
    int32 BestLapIdx = INDEX_NONE;
    double BestLapTimeS = TNumericLimits<double>::Max();

    for (int32 Pos = 0; Pos < Results.Num(); ++Pos)
    {
        auto& Row = Results[Pos];
        Row.FinalPosition = Pos + 1;
        Row.GapToWinnerS = FMath::Max(0.0, Row.AdjustedTotalTimeS - WinnerAdjustedS);
        if (Row.BestCleanLapS > 1.0 && Row.BestCleanLapS < BestLapTimeS - 1.e-4)
        {
            BestLapTimeS = Row.BestCleanLapS;
            BestLapIdx = Pos;
        }
    }

    if (BestLapIdx != INDEX_NONE)
    {
        Results[BestLapIdx].bHasFastestLap = true;
    }

    return Results;
}

double WrapStationDeltaM(double EgoStationM, double OtherStationM, double TrackLengthM)
{
    return TourAI::FTourAISpatialField::WrapStationDeltaM(EgoStationM, OtherStationM, TrackLengthM);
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
    const TourAI::FTrackPreviewView* TrackPreview,
    const TourAI::FDriverDNA* DriverDNA)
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
        InOutMemory = {};
        return Out;
    }

    const double SafeDt = FMath::Max(1.e-4, Dt);
    ++InOutMemory.TickCounter;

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
    EgoKin.FilteredAccelMps2 = Ego.bHasFilteredAccel ? Ego.FilteredAccelMps2 : Ego.AccelMps2;
    EgoKin.bHasFilteredAccel = true;
    EgoKin.LateralVelMps = InOutMemory.EgoLateralVelMps;
    EgoKin.HalfWidthM = Ego.HalfWidthM;
    EgoKin.HalfLengthM = Ego.HalfLengthM;
    EgoKin.FrontOverhangM = Ego.FrontOverhangM;
    EgoKin.RearOverhangM = Ego.RearOverhangM;
    EgoKin.bIsHuman = Ego.bIsHuman;
    EgoKin.bRecovering = Ego.bRecovering;
    EgoKin.TotalProgressM = Ego.TotalProgressM;
    EgoKin.LapsBehind = Ego.LapsBehind;
    EgoKin.bOnTimedFlyingLap = Ego.bOnTimedFlyingLap;
    EgoKin.bFinishedRace = Ego.bFinishedRace;

    for (const FCarTrackState& Car : AllCars)
    {
        if (NumKinCars >= MaxStackCars) break;
        TourAI::FCarKinematicInput& K = KinCars[NumKinCars++];
        K.CarIndex = Car.CarIndex;
        K.StationM = Car.StationM;
        K.LateralM = Car.LateralM;
        K.SpeedMps = Car.SpeedMps;
        K.AccelMps2 = Car.AccelMps2;
        if (Car.CarIndex == Ego.CarIndex)
        {
            K.LateralVelMps = InOutMemory.EgoLateralVelMps;
            K.FilteredAccelMps2 = EgoKin.FilteredAccelMps2;
            K.bHasFilteredAccel = true;
        }
        else
        {
            RaceSessionDetail::UpdateAndGetRivalMotion(
                InOutMemory, Car.CarIndex, Car.LateralM,
                Car.AccelMps2, Car.bHasFilteredAccel, Car.FilteredAccelMps2, SafeDt,
                K.LateralVelMps, K.FilteredAccelMps2);
            K.bHasFilteredAccel = true;
        }
        K.HalfWidthM = Car.HalfWidthM;
        K.HalfLengthM = Car.HalfLengthM;
        K.FrontOverhangM = Car.FrontOverhangM;
        K.RearOverhangM = Car.RearOverhangM;
        K.bIsHuman = Car.bIsHuman;
        K.bRecovering = Car.bRecovering;
        K.TotalProgressM = Car.TotalProgressM;
        K.LapsBehind = Car.LapsBehind;
        K.bOnTimedFlyingLap = Car.bOnTimedFlyingLap;
        K.bFinishedRace = Car.bFinishedRace;
    }

    // 1. Build 360-degree Spatial Field, 3.5 s kinodynamic trajectories, 65-70 m GT3 wake & corridor slices.
    TourAI::FSpatialField SpatialField;
    TourAI::FTourAISpatialField::BuildSpatialField(EgoKin, KinCars.GetData(), NumKinCars, LocalPreview, SpatialField);

    // Sample near (0..45 m) and mid (0..85 m) curvature envelopes directly from LocalPreview.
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

    // AI 4.3 Wave 1: Unified single-source-of-truth legal asphalt corridor (replaces 5 legacy duplicates).
    const double SafeHalfW = TourAI::FTourAILateralSafety::ComputeCornerSafeCorridorM(
        TrackHalfWidthM, Ego.HalfWidthM, Ego.SpeedMps, AbsUpcomingKGlobal, false);

    const TourAI::FDriverDNA ResolvedDNA = DriverDNA
        ? *DriverDNA
        : TourAI::FDriverDNA::ForArchetype(TourAI::FDriverDNA::FromLegacyPersonality(uint8(Personality.Kind)));

    // 2. Evaluate 2-3 Corner Multi-Corner Tactical Horizon (350-650 m), race phase, pull-out timing,
    //    Step 13 3-zone tire thermal pacing, and dirty-air escape.
    TourAI::FTourAITacticalPlanner::FTacticalEvalInput TactIn;
    TactIn.Ego = EgoKin;
    TactIn.LapCount = Ego.LapCount;
    TactIn.LapGoal = Ego.LapGoal;
    TactIn.TotalProgressM = Ego.TotalProgressM;
    TactIn.GridLateralOffsetM = Ego.GridLateralOffsetM;
    TactIn.SafeHalfWidthM = SafeHalfW;
    TactIn.PlannedLineLatM = PlannedLineLateralM;
    TactIn.UpcomingSignedCurvInvM = UpcomingSignedCurvatureInvM;
    TactIn.NearCurvAbs = NearCurvAbs;
    TactIn.MidCurvAbs = MidCurvAbs;
    TactIn.SideBySideClearanceM = Personality.SideBySideClearanceM;
    TactIn.DefenseAssertiveness = Personality.DefenseAssertiveness;
    TactIn.SpatialField = &SpatialField;
    TactIn.TrackPreview = &LocalPreview;
    TactIn.Thermal = Ego.Thermal;
    TactIn.DriverDNA = ResolvedDNA;
    const TourAI::FTacticalHorizonPlan Horizon = TourAI::FTourAITacticalPlanner::EvaluateHorizon(TactIn);

    // 3. Synchronize FRacecraftMemory <-> FManeuverMemory (stack POD, zero heap) and invoke
    //    the Full 10-Play FIA Maneuver Engine + Hard FIA Rules of Engagement Verifier.
    TourAI::FManeuverMemory ManMem;
    ManMem.ChosenPassSign = InOutMemory.ChosenPassSign;
    ManMem.TargetCarIndex = InOutMemory.TargetCarIndex;
    ManMem.HoldTimerS = InOutMemory.HoldTimerS;
    ManMem.AttackCommitTimerS = InOutMemory.AttackCommitTimerS;
    ManMem.CommittedPassSign = InOutMemory.CommittedPassSign;
    ManMem.CommittedTargetId = InOutMemory.CommittedTargetId;
    ManMem.DefendHoldTimerS = InOutMemory.DefendHoldTimerS;
    ManMem.DefendShiftM = InOutMemory.DefendShiftM;
    ManMem.LastDesiredOffsetM = InOutMemory.LastDesiredOffsetM;
    ManMem.DefendMovesUsedThisStraight = InOutMemory.DefendMovesUsedThisStraight;
    ManMem.LastDefenseResetCornerId = InOutMemory.LastDefenseResetCornerId;
    ManMem.ActiveManeuver = InOutMemory.ActiveManeuver;
    ManMem.ActiveLaneSlot = InOutMemory.ActiveLaneSlot;
    ManMem.DummyFeintTimerS = InOutMemory.DummyFeintTimerS;
    ManMem.DummyFeintSign = InOutMemory.DummyFeintSign;
    ManMem.DummyFeintTargetCar = InOutMemory.DummyFeintTargetCar;
    ManMem.DummyFeintsUsedThisStraight = InOutMemory.DummyFeintsUsedThisStraight;
    ManMem.LastFeintResetCornerId = InOutMemory.LastFeintResetCornerId;
    ManMem.SwitchbackArmedTimerS = InOutMemory.SwitchbackArmedTimerS;
    ManMem.SwitchbackTargetCar = InOutMemory.SwitchbackTargetCar;
    ManMem.ExitProtectTimerS = InOutMemory.ExitProtectTimerS;
    ManMem.BrakingLockedLatM = InOutMemory.BrakingLockedLatM;
    ManMem.bBrakingLatLocked = InOutMemory.bBrakingLatLocked;
    ManMem.FollowStateHoldS = InOutMemory.FollowStateHoldS;
    ManMem.PrevFollowCapMps = InOutMemory.PrevFollowCapMps;
    ManMem.bWasYielding = InOutMemory.bWasYielding;
    ManMem.SlowDeadlockTimerS = InOutMemory.SlowDeadlockTimerS;
    ManMem.bBlueFlagActive = InOutMemory.bBlueFlagActive;
    ManMem.BlueFlagLeaderCarIndex = InOutMemory.BlueFlagLeaderCarIndex;
    ManMem.BlueFlagYieldSign = InOutMemory.BlueFlagYieldSign;
    ManMem.LatticeMem = InOutMemory.LatticeMem;

    TourAI::FTourAIManeuverEngine::FManeuverEvalInput ManIn;
    ManIn.Ego = EgoKin;
    ManIn.AllCars = KinCars.GetData();
    ManIn.NumCars = NumKinCars;
    ManIn.TrackLengthM = TrackLengthM;
    ManIn.SafeHalfWidthM = SafeHalfW;
    ManIn.RawHalfWidthM = TrackHalfWidthM;
    ManIn.PlannedLineLatM = PlannedLineLateralM;
    ManIn.UpcomingSignedCurvInvM = UpcomingSignedCurvatureInvM;
    ManIn.NearCurvAbs = NearCurvAbs;
    ManIn.MidCurvAbs = MidCurvAbs;
    ManIn.GridLateralOffsetM = Ego.GridLateralOffsetM;
    ManIn.RaceElapsedS = Ego.RaceElapsedS;
    ManIn.TotalProgressM = Ego.TotalProgressM;
    ManIn.LapCount = Ego.LapCount;
    ManIn.Dt = SafeDt;
    ManIn.bHasTrackSamples = LocalPreview.HasSamples();
    ManIn.DifficultyTier = Ego.DifficultyTier;
    ManIn.bDisableAttackDefense = Ego.bFinishedRace;
    ManIn.Personality.FollowingGapTimeS = Personality.FollowingGapTimeS;
    ManIn.Personality.MinFollowGapM = Personality.MinFollowGapM;
    ManIn.Personality.OvertakeCommitThresholdMps = Personality.OvertakeCommitThresholdMps;
    ManIn.Personality.InsideDiveBias = Personality.InsideDiveBias;
    ManIn.Personality.DefenseAssertiveness = Personality.DefenseAssertiveness;
    ManIn.Personality.SideBySideClearanceM = Personality.SideBySideClearanceM;
    ManIn.DriverDNA = ResolvedDNA;
    ManIn.SpatialField = &SpatialField;
    ManIn.Horizon = &Horizon;
    ManIn.TrackPreview = &LocalPreview;

    const TourAI::FManeuverPlan ManPlan = TourAI::FTourAIManeuverEngine::Evaluate(ManIn, ManMem);

    // Copy updated memory back into FRacecraftMemory.
    InOutMemory.ChosenPassSign = ManMem.ChosenPassSign;
    InOutMemory.TargetCarIndex = ManMem.TargetCarIndex;
    InOutMemory.HoldTimerS = ManMem.HoldTimerS;
    InOutMemory.AttackCommitTimerS = ManMem.AttackCommitTimerS;
    InOutMemory.CommittedPassSign = ManMem.CommittedPassSign;
    InOutMemory.CommittedTargetId = ManMem.CommittedTargetId;
    InOutMemory.DefendHoldTimerS = ManMem.DefendHoldTimerS;
    InOutMemory.DefendShiftM = ManMem.DefendShiftM;
    InOutMemory.LastDesiredOffsetM = ManMem.LastDesiredOffsetM;
    InOutMemory.DefendMovesUsedThisStraight = ManMem.DefendMovesUsedThisStraight;
    InOutMemory.LastDefenseResetCornerId = ManMem.LastDefenseResetCornerId;
    InOutMemory.ActiveManeuver = ManMem.ActiveManeuver;
    InOutMemory.ActiveLaneSlot = ManMem.ActiveLaneSlot;
    InOutMemory.DummyFeintTimerS = ManMem.DummyFeintTimerS;
    InOutMemory.DummyFeintSign = ManMem.DummyFeintSign;
    InOutMemory.DummyFeintTargetCar = ManMem.DummyFeintTargetCar;
    InOutMemory.DummyFeintsUsedThisStraight = ManMem.DummyFeintsUsedThisStraight;
    InOutMemory.LastFeintResetCornerId = ManMem.LastFeintResetCornerId;
    InOutMemory.SwitchbackArmedTimerS = ManMem.SwitchbackArmedTimerS;
    InOutMemory.SwitchbackTargetCar = ManMem.SwitchbackTargetCar;
    InOutMemory.ExitProtectTimerS = ManMem.ExitProtectTimerS;
    InOutMemory.BrakingLockedLatM = ManMem.BrakingLockedLatM;
    InOutMemory.bBrakingLatLocked = ManMem.bBrakingLatLocked;
    InOutMemory.FollowStateHoldS = ManMem.FollowStateHoldS;
    InOutMemory.PrevFollowCapMps = ManMem.PrevFollowCapMps;
    InOutMemory.bWasYielding = ManMem.bWasYielding;
    InOutMemory.SlowDeadlockTimerS = ManMem.SlowDeadlockTimerS;
    InOutMemory.bBlueFlagActive = ManMem.bBlueFlagActive;
    InOutMemory.BlueFlagLeaderCarIndex = ManMem.BlueFlagLeaderCarIndex;
    InOutMemory.BlueFlagYieldSign = ManMem.BlueFlagYieldSign;
    InOutMemory.LatticeMem = ManMem.LatticeMem;

    // 3b. Advance deterministic cognitive pressure & bounded micro-mistake model (RFC Section 4.3).
    //     Hard invariant: ZERO unforced clean-air mistakes on High or any tier!
    TourAI::FTourAITacticalPlanner::FPressureEvalInput PressIn;
    PressIn.Ego = EgoKin;
    PressIn.LapCount = Ego.LapCount;
    PressIn.Dt = SafeDt;
    PressIn.SafeHalfWidthM = SafeHalfW;
    PressIn.PlannedLineLatM = PlannedLineLateralM;
    PressIn.bSideBySide = ManPlan.bSideBySide;
    PressIn.bActiveDefense = TourAI::IsDefensivePlay(ManPlan.Maneuver);
    PressIn.bHighDifficulty = Ego.bHighDifficulty;
    PressIn.SpatialField = &SpatialField;
    PressIn.Horizon = &Horizon;
    PressIn.Thermal = Ego.Thermal;
    PressIn.DriverDNA = ResolvedDNA;
    const TourAI::FPressureMistakeOutput MistakeOut =
        TourAI::FTourAITacticalPlanner::UpdatePressureAndMistakes(PressIn, InOutMemory.PressureState);

    // 4. Populate FRacecraftDecision with full 3.0-C metadata + backward-compatible ERacecraftState.
    // Pillar 4: Preserve exact solved TUMFTM racing line in Free Air (Clear & !bActive) with ZERO
    // artificial SafeHalfW clamping or phantom lateral offset leak!
    const bool bPureFreeAir = (!ManPlan.bActive && ManPlan.Maneuver == TourAI::EManeuverType::Clear && ManPlan.FiaFlags == 0);
    const double EffectiveLatBound = (ManPlan.Maneuver == TourAI::EManeuverType::Clear && ManPlan.FiaFlags == 0)
        ? FMath::Max(SafeHalfW, FMath::Abs(PlannedLineLateralM)) : SafeHalfW;
    const double ClampedTrackLat = bPureFreeAir
        ? PlannedLineLateralM
        : ((ManPlan.TargetTrackLatM == PlannedLineLateralM)
            ? PlannedLineLateralM : FMath::Clamp(ManPlan.TargetTrackLatM, -EffectiveLatBound, EffectiveLatBound));
    const ERacecraftState LegacyState = RaceSessionDetail::MapManeuverToLegacyState(
        ManPlan.Maneuver, ManPlan.bSideBySide);

    Out.State = LegacyState;
    Out.Maneuver = ManPlan.Maneuver;
    Out.LaneSlot = ManPlan.LaneSlot;
    Out.PrimaryOpponentIndex = ManPlan.PrimaryOpponentIndex;
    Out.NearestGapM = SpatialField.NearestGapM;
    Out.MinTtcS = SpatialField.MinOverallTtcS;
    Out.AeroDraft = SpatialField.Wake.DraftFactor;
    Out.DefendShiftAppliedM = ManPlan.DefendShiftAppliedM;
    Out.ThermalPaceScale = Horizon.ThermalPaceScale;
    Out.ThermalGripConservatism = Horizon.ThermalGripConservatism;
    Out.MistakeOut = MistakeOut;
    Out.FiaFlags = ManPlan.FiaFlags;
    Out.bSideBySide = ManPlan.bSideBySide;
    Out.bThreatenedDefenseApproach = ManPlan.bThreatenedDefenseApproach;
    Out.LatticeWinnerId = ManPlan.LatticeWinnerId;
    Out.LatticeValidMask = ManPlan.LatticeValidMask;
    Out.NominalLineLatM = ManPlan.NominalLineLatM;
    Out.DriverMode = ManPlan.DriverMode;

    Out.DriverInput.LateralOffsetM = ClampedTrackLat - PlannedLineLateralM;
    Out.DriverInput.TargetTrackLateralM = ClampedTrackLat;
    Out.DriverInput.bUseTrackCenterlineLat = ManPlan.bUseTrackCenterlineLat;
    Out.DriverInput.BlendRateMps = ManPlan.BlendRateMps;
    Out.DriverInput.QuinticPoly = ManPlan.QuinticPoly;
    Out.DriverInput.QuinticNextLatM = ManPlan.QuinticNextLatM;
    Out.DriverInput.QuinticSlope = ManPlan.QuinticSlope;
    Out.DriverInput.QuinticCurvInvM = ManPlan.QuinticCurvInvM;
    Out.DriverInput.NearestRivalGapM = SpatialField.NearestGapM;
    Out.DriverInput.bHasQuinticPoly = ManPlan.bHasQuinticPoly;
    Out.DriverInput.LongitudinalSpeedCapMps = ManPlan.SpeedCapMps;
    Out.DriverInput.LeadAccelMps2 = ManPlan.LeadAccelMps2;
    Out.DriverInput.GapErrorM = ManPlan.GapErrorM;
    Out.DriverInput.FollowAccelCmdMps2 = ManPlan.FollowAccelCmdMps2;
    Out.DriverInput.FollowLaneWeight = ManPlan.FollowLaneWeight;
    Out.DriverInput.InlineTtcS = ManPlan.InlineTtcS;
    Out.DriverInput.InlineBumperGapM = ManPlan.InlineBumperGapM;
    Out.DriverInput.AeroDraft = SpatialField.Wake.DraftFactor;
    Out.DriverInput.bHasLongitudinalLead = ManPlan.bHasLongitudinalLead;
    Out.DriverInput.bHasContinuousFollow = ManPlan.bHasContinuousFollow;
    Out.DriverInput.State = uint8(LegacyState);
    Out.DriverInput.bActive = ManPlan.bActive;
    Out.DriverInput.bSideBySide = ManPlan.bSideBySide;
    Out.DriverInput.bCommittedAttack = ManPlan.bCommittedAttack;
    Out.DriverInput.bTwoWideExitRelease = ManPlan.bTwoWideExitRelease;
    Out.DriverInput.bActiveInsideDefense = TourAI::IsDefensivePlay(ManPlan.Maneuver)
        && (Ego.TotalProgressM >= TourAI::FrenetLatticeCal::DefenseInsideCostMinProgressM);
    Out.DriverInput.ThermalPaceScale = Horizon.ThermalPaceScale;
    Out.DriverInput.ThermalGripConservatism = Horizon.ThermalGripConservatism;
    Out.DriverInput.Thermal = Ego.Thermal;
    Out.DriverInput.MistakeBrakeDelayM = MistakeOut.bMistakeActive ? MistakeOut.BrakeDelayBiasM : 0.0;
    Out.DriverInput.MistakeApexWideOffsetM = (MistakeOut.bMistakeActive && !ManPlan.bSideBySide)
        ? MistakeOut.ApexWideOffsetM : 0.0;
    Out.DriverInput.MistakeExitThrottleScale = MistakeOut.bMistakeActive ? MistakeOut.ExitThrottleScale : 1.0;
    Out.DriverInput.YellowFlagStopGapM = ManPlan.YellowFlagStopGapM;
    Out.DriverInput.YellowFlagObstacleSpeedMps = ManPlan.YellowFlagObstacleSpeedMps;
    Out.DriverInput.bYellowFlagBlocked = ManPlan.bYellowFlagBlocked;
    Out.DriverInput.DriverMode = ManPlan.DriverMode;
    Out.DriverInput.BlueFlagSpeedScale = ManPlan.BlueFlagSpeedScale;

    return Out;
}

void FCarTelemetryStats::Reset()
{
    *this = FCarTelemetryStats();
    for (int32 I = 0; I < TourAI::ManeuverTypeCount; ++I)
    {
        ManeuverSamples[I] = 0;
        ManeuverActivations[I] = 0;
    }
    for (int32 B = 0; B < PackLatDivNumBins; ++B)
    {
        PackLatDivBins[B] = 0;
    }
    for (int32 C = 0; C < TourAI::MaxLatticeCandidates; ++C)
    {
        LatticeWinSamples[C] = 0;
        LatticeCloseWinSamples[C] = 0;
        LatticeCloseValidSamples[C] = 0;
    }
}

void FCarTelemetryStats::RecordRacecraftDecision(double Dt, const FRacecraftDecision& Decision,
    int32 CurrentRank, double TotalProgressM, double EgoLateralM, double EgoAccelMps2,
    bool bHasCloseRearThreat, double RearThreatLateralM,
    const TourAI::FPressureMistakeState* PressureState,
    const TourAI::FAITireThermalSnapshot* Thermal,
    bool bHasCloseRival25m,
    bool bStraightApproach)
{
    const double SafeDt = FMath::Max(1.e-4, Dt);
    const uint8 MIdx = FMath::Min<uint8>(uint8(Decision.Maneuver), uint8(TourAI::ManeuverTypeCount - 1));
    ++ManeuverSamples[MIdx];
    if (Decision.Maneuver != PrevManeuver)
    {
        ++ManeuverActivations[MIdx];
        PrevManeuver = Decision.Maneuver;
    }

    if (TotalProgressM >= 350.0)
    {
        const int32 WIdx = FMath::Clamp(int32(Decision.LatticeWinnerId), 0, TourAI::MaxLatticeCandidates - 1);
        ++LatticePostLaunchSamples;
        ++LatticeWinSamples[WIdx];
        if (bHasCloseRival25m)
        {
            ++LatticeCloseSamples;
            ++LatticeCloseWinSamples[WIdx];
            for (int32 C = 0; C < TourAI::MaxLatticeCandidates; ++C)
            {
                if (Decision.LatticeValidMask & uint16(1u << C))
                    ++LatticeCloseValidSamples[C];
            }
            if (bStraightApproach)
            {
                const double ActOffM = FMath::Abs(EgoLateralM - Decision.NominalLineLatM);
                const double CmdOffM = FMath::Abs(Decision.DriverInput.TargetTrackLateralM - Decision.NominalLineLatM);
                ++CloseApproachSamples;
                CloseApproachActOffSumM += ActOffM;
                CloseApproachActOffMaxM = FMath::Max(CloseApproachActOffMaxM, ActOffM);
                CloseApproachCmdOffMaxM = FMath::Max(CloseApproachCmdOffMaxM, CmdOffM);
                if (ActOffM >= 0.80) ++CloseApproachActOff080Samples;
                if (ActOffM >= 1.80) ++CloseApproachActOff180Samples;
                if (ActOffM >= 2.80) ++CloseApproachActOff280Samples;
                if (CmdOffM >= 1.80) ++CloseApproachCmdOff180Samples;
                if (CmdOffM >= 2.80) ++CloseApproachCmdOff280Samples;
            }
        }
    }

    if (Decision.bSideBySide)
    {
        SideBySideSeconds += SafeDt;
        ActiveSbsRunS += SafeDt;
        if (!bCountedCurrentSbs2s && ActiveSbsRunS >= 2.0)
        {
            ++SustainedSbsBattles2s;
            bCountedCurrentSbs2s = true;
        }
    }
    else
    {
        ActiveSbsRunS = 0.0;
        bCountedCurrentSbs2s = false;
    }

    if (PressureState)
    {
        PressureMistakesTriggered = PressureState->MistakesTriggered;
        CleanAirMistakesTriggered = PressureState->CleanAirMistakes;
        PeakPressureLevel = FMath::Max(PeakPressureLevel, PressureState->PeakPressureLevel);
    }
    if (Thermal && Thermal->bValid)
    {
        PeakFrontFlashC = FMath::Max(PeakFrontFlashC, Thermal->FrontMaxFlashC);
        PeakRearFlashC = FMath::Max(PeakRearFlashC, Thermal->RearMaxFlashC);
        PeakFrontTreadC = FMath::Max(PeakFrontTreadC, Thermal->FrontMeanTreadC);
        PeakRearTreadC = FMath::Max(PeakRearTreadC, Thermal->RearMeanTreadC);
        MinThermalPaceScale = FMath::Min(MinThermalPaceScale, Decision.ThermalPaceScale);
        if (Decision.ThermalPaceScale < 0.9995 || Decision.ThermalGripConservatism < 0.9995)
        {
            ++ThermalCouplingSamples;
        }
    }
    if (Decision.bThreatenedDefenseApproach)
    {
        ++ThreatenedDefenseSamples;
    }
    if (TourAI::IsDefensivePlay(Decision.Maneuver))
    {
        MaxDefendShiftM = FMath::Max(MaxDefendShiftM, Decision.DefendShiftAppliedM);
        if (Decision.DefendShiftAppliedM >= 1.25)
        {
            ++DefendShiftOver125Samples;
        }
    }

    if (Decision.FiaFlags & TourAI::ToMask(TourAI::EFIAEnforcementFlags::BlockedMoveUnderBraking))
        ++FiaMoveUnderBrakeBlocks;
    if (Decision.FiaFlags & TourAI::ToMask(TourAI::EFIAEnforcementFlags::BlockedSecondDefenseMove))
        ++FiaSecondMoveBlocks;
    if (Decision.FiaFlags & TourAI::ToMask(TourAI::EFIAEnforcementFlags::BlockedDiveBombNoOverlap))
        ++FiaDiveBombBlocks;
    if (Decision.FiaFlags & TourAI::ToMask(TourAI::EFIAEnforcementFlags::Enforced3WideLift))
        ++Fia3WideLifts;

    // Audit R6 moving-under-braking compliance: flag if a defensive lateral shift > 0.35 m toward
    // a close rear threat (< 20 m) is commanded while braking hard (Accel < -2.2 m/s^2).
    if (bHasCloseRearThreat && EgoAccelMps2 < -2.2 && TourAI::IsDefensivePlay(Decision.Maneuver)
        && Decision.Maneuver != TourAI::EManeuverType::ExitProtectionDefense)
    {
        const double CmdDelta = Decision.DriverInput.TargetTrackLateralM - EgoLateralM;
        const bool bTowardRear = (CmdDelta * (RearThreatLateralM - EgoLateralM)) > 0.0;
        if (bTowardRear && FMath::Abs(CmdDelta) > 0.35)
        {
            ++FiaMovingUnderBrakingViolations;
        }
    }
    PrevDecisionLateralM = EgoLateralM;
    bHasPrevDecisionLat = true;

    // Track genuine completed on-track passes (excluding Lap 1 launch < 350 m, requiring >= 1.2 s hold).
    if (CurrentRank > 0)
    {
        if (ConfirmedRank <= 0)
        {
            ConfirmedRank = CurrentRank;
            PendingRank = CurrentRank;
            PendingRankTimerS = 0.0;
        }
        else if (TotalProgressM < 350.0)
        {
            // Establish post-launch baseline rank at 350 m.
            ConfirmedRank = CurrentRank;
            PendingRank = CurrentRank;
            PendingRankTimerS = 0.0;
        }
        else
        {
            if (CurrentRank == PendingRank)
            {
                PendingRankTimerS += SafeDt;
                if (PendingRankTimerS >= 0.75 && PendingRank != ConfirmedRank)
                {
                    if (PendingRank < ConfirmedRank)
                    {
                        CompletedPasses += (ConfirmedRank - PendingRank);
                        LastPassTrackProgressM = TotalProgressM;
                    }
                    ConfirmedRank = PendingRank;
                }
            }
            else
            {
                PendingRank = CurrentRank;
                PendingRankTimerS = 0.0;
            }
        }
        PrevRank = CurrentRank;
    }
}

int32 FCarTelemetryStats::DistinctOffensivePlaysTriggered() const
{
    static constexpr TourAI::EManeuverType OffPlays[] = {
        TourAI::EManeuverType::SlipstreamLatePullInside,
        TourAI::EManeuverType::InsideLateBrakeDive,
        TourAI::EManeuverType::OutsideSweepMomentum,
        TourAI::EManeuverType::OverUnderCutback,
        TourAI::EManeuverType::DummyFeint,
        TourAI::EManeuverType::SustainedSideBySide
    };
    int32 Count = 0;
    for (TourAI::EManeuverType P : OffPlays)
        if (ManeuverActivations[uint8(P)] > 0) ++Count;
    return Count;
}

int32 FCarTelemetryStats::DistinctDefensivePlaysTriggered() const
{
    static constexpr TourAI::EManeuverType DefPlays[] = {
        TourAI::EManeuverType::ProactiveOneMoveInside,
        TourAI::EManeuverType::MidTrackSqueeze,
        TourAI::EManeuverType::ExitProtectionDefense,
        TourAI::EManeuverType::MultiCarMirrorManagement
    };
    int32 Count = 0;
    for (TourAI::EManeuverType P : DefPlays)
        if (ManeuverActivations[uint8(P)] > 0) ++Count;
    return Count;
}

void FCarTelemetryStats::RecordPackTick(const TArray<FCarTrackState>& AllCars, double TrackLengthM, double AiTickDurationMs,
    const TArray<FCarStanding>* Standings, const FLeaderTimingBuffer* LeaderTiming)
{
    if (AiTickDurationMs >= 0.0 && FMath::IsFinite(AiTickDurationMs))
    {
        AiTickTimeSumMs += AiTickDurationMs;
        ++AiTickSamples;
    }

    const int32 N = AllCars.Num();
    if (N < 2 || TrackLengthM <= 1.0) return;

    if (!bPackTelemetryInit)
    {
        bPackTelemetryInit = true;
        for (int32 M = 0; M < PackMilestoneCount; ++M) LeaderMilestoneTimeS[M] = -1.0;
        for (int32 C = 0; C < PackMaxCars; ++C)
        {
            CarPrevProgressM[C] = -1.0e9;
            CarPrevHudGapS[C] = 0.0;
            CarMinCornerSpeedKph[C] = 999.0;
            CarLap1FinishTimeS[C] = -1.0;
            CarLap2FinishTimeS[C] = -1.0;
        }
        PackPrevElapsedS = -1.0;
        PackPrevLeaderProgressM = -1.0;
    }

    const int32 TrackedN = FMath::Min(N, PackMaxCars);
    PackCarCountObserved = FMath::Max(PackCarCountObserved, TrackedN);

    for (int32 I = 0; I < N; ++I)
    {
        const FCarTrackState& A = AllCars[I];
        if (A.bStartHold || A.TotalProgressM < 350.0 || A.SpeedMps < 15.0) continue;
        for (int32 J = I + 1; J < N; ++J)
        {
            const FCarTrackState& B = AllCars[J];
            if (B.bStartHold || B.TotalProgressM < 350.0 || B.SpeedMps < 15.0) continue;
            const double Ds = FMath::Abs(WrapStationDeltaM(A.StationM, B.StationM, TrackLengthM));
            const double RefV = FMath::Max(18.0, 0.5 * (A.SpeedMps + B.SpeedMps));
            const double GapS = Ds / RefV;
            if (GapS <= 1.50)
            {
                const double AbsDn = FMath::Abs(A.LateralM - B.LateralM);
                const int32 Bin = FMath::Clamp(int32(FMath::FloorToDouble(AbsDn / 0.10)), 0, PackLatDivNumBins - 1);
                ++PackLatDivBins[Bin];
                ++PackLatDivTotalSamples;
                if (GapS <= 1.20)
                {
                    ++PackCloseTotalSamples;
                    if (AbsDn < 0.35)
                    {
                        ++SingleFileCloseSamples;
                    }
                }
            }
        }
    }

    // --- AI 4.0 R9 Pack-Compression & FIA Timing Accuracy Telemetry ---
    const double RaceElapsedS = AllCars[0].RaceElapsedS;
    if (AllCars[0].bStartHold || !FMath::IsFinite(RaceElapsedS))
    {
        return;
    }

    // Find current leader progress & per-car HUD GapToLeaderS from Standings (zero-heap stack lookup).
    TStaticArray<double, PackMaxCars> CurHudGapByCar;
    for (int32 C = 0; C < PackMaxCars; ++C) CurHudGapByCar[C] = 0.0;
    int32 LeaderCarIdx = 0;
    double LeaderProgressM = -1.0e9;
    for (int32 I = 0; I < TrackedN; ++I)
    {
        if (AllCars[I].TotalProgressM > LeaderProgressM)
        {
            LeaderProgressM = AllCars[I].TotalProgressM;
            LeaderCarIdx = I;
        }
    }
    if (Standings && Standings->Num() >= 2)
    {
        LeaderCarIdx = FMath::Clamp((*Standings)[0].CarIndex, 0, TrackedN - 1);
        LeaderProgressM = (*Standings)[0].TotalProgressM;
        for (const FCarStanding& Row : *Standings)
        {
            if (Row.CarIndex >= 0 && Row.CarIndex < PackMaxCars)
            {
                CurHudGapByCar[Row.CarIndex] = Row.GapToLeaderS;
            }
        }
    }

    // 1. Record exact leader crossing times at independent 100 m progress milestones.
    if (PackPrevElapsedS >= 0.0 && RaceElapsedS > PackPrevElapsedS && LeaderProgressM > PackPrevLeaderProgressM)
    {
        const int32 StartM = FMath::Max(1, int32(FMath::FloorToDouble(FMath::Max(0.0, PackPrevLeaderProgressM) / PackMilestoneStepM)) + 1);
        const int32 EndM = FMath::Min(PackMilestoneCount - 1, int32(FMath::FloorToDouble(LeaderProgressM / PackMilestoneStepM)));
        const double DProg = LeaderProgressM - PackPrevLeaderProgressM;
        for (int32 M = StartM; M <= EndM; ++M)
        {
            if (LeaderMilestoneTimeS[M] < 0.0)
            {
                const double TargetM = double(M) * PackMilestoneStepM;
                const double Frac = FMath::Clamp((TargetM - PackPrevLeaderProgressM) / DProg, 0.0, 1.0);
                LeaderMilestoneTimeS[M] = FMath::Lerp(PackPrevElapsedS, RaceElapsedS, Frac);
            }
        }
    }

    // 2. Per-car post-launch corner min speed, exact End-L1/End-L2 crossing times,
    //    and independent HUD vs True Gap accuracy audit at every 100 m milestone.
    bool bAllFinishedL1 = true;
    bool bAllFinishedL2 = true;
    double MinL1T = 1.0e9, MaxL1T = -1.0;
    double MinL2T = 1.0e9, MaxL2T = -1.0;

    for (int32 I = 0; I < TrackedN; ++I)
    {
        const FCarTrackState& St = AllCars[I];
        const double CurProg = St.TotalProgressM;
        const double PrevProg = CarPrevProgressM[I];
        const double CurHudGap = CurHudGapByCar[I];
        const double SpeedKph = St.SpeedMps * 3.6;

        if (CurProg >= PackCornerMinLaunchProgressM && FMath::IsFinite(SpeedKph))
        {
            CarMinCornerSpeedKph[I] = FMath::Min(CarMinCornerSpeedKph[I], SpeedKph);
        }

        if (PackPrevElapsedS >= 0.0 && RaceElapsedS > PackPrevElapsedS && PrevProg > -1.0e8 && CurProg > PrevProg)
        {
            const double DProg = CurProg - PrevProg;
            if (CarLap1FinishTimeS[I] < 0.0 && PrevProg < TrackLengthM && CurProg >= TrackLengthM)
            {
                const double Frac = FMath::Clamp((TrackLengthM - PrevProg) / DProg, 0.0, 1.0);
                CarLap1FinishTimeS[I] = FMath::Lerp(PackPrevElapsedS, RaceElapsedS, Frac);
            }
            if (CarLap2FinishTimeS[I] < 0.0 && PrevProg < 2.0 * TrackLengthM && CurProg >= 2.0 * TrackLengthM)
            {
                const double Frac = FMath::Clamp((2.0 * TrackLengthM - PrevProg) / DProg, 0.0, 1.0);
                CarLap2FinishTimeS[I] = FMath::Lerp(PackPrevElapsedS, RaceElapsedS, Frac);
            }

            if (I != LeaderCarIdx && Standings && Standings->Num() >= 2)
            {
                const int32 StartM = FMath::Max(1, int32(FMath::FloorToDouble(FMath::Max(0.0, PrevProg) / PackMilestoneStepM)) + 1);
                const int32 EndM = FMath::Min(PackMilestoneCount - 1, int32(FMath::FloorToDouble(CurProg / PackMilestoneStepM)));
                for (int32 M = StartM; M <= EndM; ++M)
                {
                    if (LeaderMilestoneTimeS[M] >= 0.0)
                    {
                        const double TargetM = double(M) * PackMilestoneStepM;
                        const double Frac = FMath::Clamp((TargetM - PrevProg) / DProg, 0.0, 1.0);
                        const double CarCrossT = FMath::Lerp(PackPrevElapsedS, RaceElapsedS, Frac);
                        const double TrueGapS = FMath::Max(0.0, CarCrossT - LeaderMilestoneTimeS[M]);
                        const double HudGapAtCrossS = FMath::Lerp(CarPrevHudGapS[I], CurHudGap, Frac);
                        const double AbsErrS = FMath::Abs(HudGapAtCrossS - TrueGapS);
                        if (FMath::IsFinite(AbsErrS))
                        {
                            HudVsTrueGapMaxErrS = FMath::Max(HudVsTrueGapMaxErrS, AbsErrS);
                            ++HudVsTrueGapSamples;
                        }
                    }
                }
            }
        }

        if (CarLap1FinishTimeS[I] >= 0.0)
        {
            MinL1T = FMath::Min(MinL1T, CarLap1FinishTimeS[I]);
            MaxL1T = FMath::Max(MaxL1T, CarLap1FinishTimeS[I]);
        }
        else
        {
            bAllFinishedL1 = false;
        }
        if (CarLap2FinishTimeS[I] >= 0.0)
        {
            MinL2T = FMath::Min(MinL2T, CarLap2FinishTimeS[I]);
            MaxL2T = FMath::Max(MaxL2T, CarLap2FinishTimeS[I]);
        }
        else
        {
            bAllFinishedL2 = false;
        }

        CarPrevProgressM[I] = CurProg;
        CarPrevHudGapS[I] = CurHudGap;
    }

    if (bAllFinishedL1 && MaxL1T >= MinL1T)
    {
        EndLap1GapS = MaxL1T - MinL1T;
    }
    if (bAllFinishedL2 && MaxL2T >= MinL2T)
    {
        EndLap2GapS = MaxL2T - MinL2T;
    }

    // 3. Capture t = 40 s P1-P8 True & HUD pack compression snapshot.
    if (!bCapturedT40 && RaceElapsedS >= 40.0 && Standings && Standings->Num() >= 2)
    {
        bCapturedT40 = true;
        const FCarStanding& LastRow = Standings->Last();
        T40HudGapS = LastRow.GapToLeaderS;
        double LeaderT = 0.0;
        if (LeaderTiming && LeaderTiming->TryLeaderTimeAtProgress(LastRow.TotalProgressM, LeaderT))
        {
            T40TrueGapS = FMath::Max(0.0, RaceElapsedS - LeaderT);
        }
        else
        {
            T40TrueGapS = T40HudGapS;
        }
    }

    PackPrevElapsedS = RaceElapsedS;
    PackPrevLeaderProgressM = LeaderProgressM;
}

void FCarTelemetryStats::ComputePackCornerMinSpeedStats(int32 LeaderCarIndex,
    double& OutSlowestMinKph, double& OutLeaderMinKph, double& OutMinVRatio) const
{
    OutSlowestMinKph = 0.0;
    OutLeaderMinKph = 0.0;
    OutMinVRatio = 0.0;
    if (!bPackTelemetryInit || PackCarCountObserved < 2) return;

    const int32 N = FMath::Min(PackCarCountObserved, PackMaxCars);
    const int32 ClampedLeader = FMath::Clamp(LeaderCarIndex, 0, N - 1);
    const double P1Min = CarMinCornerSpeedKph[ClampedLeader];
    if (P1Min >= 900.0 || P1Min <= 1.0) return;

    double Slowest = P1Min;
    for (int32 I = 0; I < N; ++I)
    {
        if (CarMinCornerSpeedKph[I] < 900.0)
        {
            Slowest = FMath::Min(Slowest, CarMinCornerSpeedKph[I]);
        }
    }
    OutSlowestMinKph = Slowest;
    OutLeaderMinKph = P1Min;
    OutMinVRatio = Slowest / P1Min;
}

double FCarTelemetryStats::MedianPackLatDivergenceM() const
{
    if (PackLatDivTotalSamples <= 0) return 0.0;
    const int32 Target = PackLatDivTotalSamples / 2;
    int32 Acc = 0;
    for (int32 B = 0; B < PackLatDivNumBins; ++B)
    {
        Acc += PackLatDivBins[B];
        if (Acc >= Target)
        {
            return (double(B) + 0.5) * 0.10;
        }
    }
    return (double(PackLatDivNumBins) - 0.5) * 0.10;
}

void FCarTelemetryStats::Record(double Dt, int32 LapIndex, double StationM, double SpeedKph,
    float Throttle, float Brake, float Steer,
    const TourDrive::FDriverTelemetry& DriverTel, ERacecraftState State,
    const TourTrackRegistry::FTelemetryCornerZone* TrackZones)
{
    const double SafeDt = FMath::Max(1.e-4, Dt);
    ++Samples;
    PeakSpeedKph = FMath::Max(PeakSpeedKph, SpeedKph);
    MaxLateralOffsetAbsM = FMath::Max(MaxLateralOffsetAbsM, FMath::Abs(DriverTel.LateralOffsetM));
    BrakePedalSum += Brake;
    // Corner pedal duty-cycle audit (purely observational, matches Suzuka coasting audit thresholds).
    if (SpeedKph > 15.0 && (FMath::Abs(Steer) >= 0.06f || DriverTel.CurvatureInvM >= 0.0040))
    {
        ++CornerPedalSamples;
        if (Brake >= 0.35f) ++CornerFullBrakeSamples;
        else if (Brake >= 0.05f) ++CornerTrailBrakeSamples;
        else if (Throttle < 0.05f) ++CornerCoastSamples;
        else ++CornerThrottleSamples;
    }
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

        if (AbbeyBrakeStartM < 0.0 && StationM >= Z0Brk0 && StationM <= Z0Brk1 && Brake > 0.15f)
            AbbeyBrakeStartM = StationM;
        if (BrooklandsBrakeStartM < 0.0 && StationM >= Z1Brk0 && StationM <= Z1Brk1 && Brake > 0.20f)
            BrooklandsBrakeStartM = StationM;
        if (StationM >= Z1Apx0 && StationM <= Z1Apx1)
            BrooklandsMinKph = FMath::Min(BrooklandsMinKph, SpeedKph);
        if (StoweBrakeStartM < 0.0 && StationM >= Z2Brk0 && StationM <= Z2Brk1 && Brake > 0.20f)
            StoweBrakeStartM = StationM;
        if (StationM >= Z2Apx0 && StationM <= Z2Apx1)
            StoweMinKph = FMath::Min(StoweMinKph, SpeedKph);
        if (StationM >= Z2Ext0 && StationM <= Z2Ext1)
            StoweExitKph = FMath::Max(StoweExitKph, SpeedKph);
    }
}
}
