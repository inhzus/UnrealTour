#include "TourAIDriverProfile.h"

namespace TourAI
{
FDriverDNA FDriverDNA::ForArchetype(EDriverArchetype InArchetype)
{
    FDriverDNA D;
    D.Archetype = InArchetype;
    switch (InArchetype)
    {
    case EDriverArchetype::ApexHunter:
        // The Late-Braker: V-Line (+0.75), deep trail braking, bold inside dives.
        D.LineStyleVU = +0.75;
        D.BrakeAggression = 0.92;
        D.RacecraftBoldness = 0.88;
        D.DefenseCommitment = 0.72;
        D.PressureComposure = 0.75;
        D.TireManagement = 0.40;
        break;

    case EDriverArchetype::PrecisionPace:
        // The Momentum Master: U-Line (-0.80), smooth early brake, high composure & tire care.
        D.LineStyleVU = -0.80;
        D.BrakeAggression = 0.45;
        D.RacecraftBoldness = 0.58;
        D.DefenseCommitment = 0.50;
        D.PressureComposure = 0.92;
        D.TireManagement = 0.90;
        break;

    case EDriverArchetype::DefensiveWall:
        // The Defensive Wall: V-Line (+0.45), rock-solid FIA one-move inside defense.
        D.LineStyleVU = +0.45;
        D.BrakeAggression = 0.65;
        D.RacecraftBoldness = 0.62;
        D.DefenseCommitment = 0.95;
        D.PressureComposure = 0.82;
        D.TireManagement = 0.65;
        break;

    case EDriverArchetype::TireWhisperer:
        // The Tire Whisperer: U-Line (-0.55), proactive clean-air thermal conservation.
        D.LineStyleVU = -0.55;
        D.BrakeAggression = 0.50;
        D.RacecraftBoldness = 0.65;
        D.DefenseCommitment = 0.55;
        D.PressureComposure = 0.88;
        D.TireManagement = 0.96;
        break;

    case EDriverArchetype::SwitchbackArtist:
        // The Switchback Artist: strong V-Line (+0.80), late-apex square-off & cutbacks.
        D.LineStyleVU = +0.80;
        D.BrakeAggression = 0.84;
        D.RacecraftBoldness = 0.88;
        D.DefenseCommitment = 0.60;
        D.PressureComposure = 0.78;
        D.TireManagement = 0.70;
        break;

    case EDriverArchetype::QualifyingCharger:
        // The Qualifying Charger: fast early-stint attack, lower composure & tire mgmt under pressure.
        D.LineStyleVU = -0.30;
        D.BrakeAggression = 0.95;
        D.RacecraftBoldness = 0.92;
        D.DefenseCommitment = 0.68;
        D.PressureComposure = 0.50;
        D.TireManagement = 0.28;
        break;

    case EDriverArchetype::Opportunist:
        // The Opportunist: neutral-U (-0.15), aggressive passer, softer defense, mid composure.
        D.LineStyleVU = -0.15;
        D.BrakeAggression = 0.88;
        D.RacecraftBoldness = 0.90;
        D.DefenseCommitment = 0.48;
        D.PressureComposure = 0.64;
        D.TireManagement = 0.62;
        break;

    case EDriverArchetype::Balanced:
    default:
        // Tactical Strategist / Neutral baseline: LineStyleVU=0.0 preserves solo 3.0-B bit-for-bit!
        D.Archetype = EDriverArchetype::Balanced;
        D.LineStyleVU = 0.0;
        D.BrakeAggression = 0.68;
        D.RacecraftBoldness = 0.70;
        D.DefenseCommitment = 0.65;
        D.PressureComposure = 0.85;
        D.TireManagement = 0.75;
        break;
    }
    return D;
}

EDriverArchetype FDriverDNA::DefaultGridArchetype(int32 AiOrdinal)
{
    // Item 352 AI 4.2 Wave 3: Interleaved FIA GT3 starting grid placing smooth/defensive archetypes
    // (TireWhisperer / DefensiveWall / PrecisionPace) in front/mid-pack and aggressive attackers
    // (SwitchbackArtist / ApexHunter / QualifyingCharger / Opportunist) in mid/rear-pack so
    // Single-Spec grids generate authentic Lap 1 AND Lap 2-3 pursuit & thermal-crossover battles!
    static constexpr EDriverArchetype GridOrder[DriverArchetypeCount] = {
        EDriverArchetype::TireWhisperer,     // Slot 0 (P1): Smooth U-Line tire master (PrecisionPace legacy)
        EDriverArchetype::SwitchbackArtist,  // Slot 1 (P2): V-Line cutback specialist (ApexHunter legacy)
        EDriverArchetype::PrecisionPace,     // Slot 2 (P3): Smooth U-Line momentum master (PrecisionPace legacy)
        EDriverArchetype::DefensiveWall,     // Slot 3 (P4): V-Line iron defender anchoring mid-pack C5/C7 duels
        EDriverArchetype::Balanced,          // Slot 4 (P5): Neutral tactical strategist
        EDriverArchetype::ApexHunter,        // Slot 5 (P6): Aggressive V-Line late braker charging forward
        EDriverArchetype::QualifyingCharger, // Slot 6 (P7): Early-stint sprinter charging from mid-rear
        EDriverArchetype::Opportunist        // Slot 7 (P8): Aggressive late-braking attacker from rear
    };
    const int32 Mod = ((AiOrdinal % DriverArchetypeCount) + DriverArchetypeCount) % DriverArchetypeCount;
    return GridOrder[Mod];
}

EDriverArchetype FDriverDNA::FromLegacyPersonality(uint8 LegacyPersonality)
{
    // Matches TourDrive::EAIPersonality: 0 = Balanced, 1 = ApexHunter, 2 = PrecisionPace.
    switch (LegacyPersonality)
    {
    case 1:  return EDriverArchetype::ApexHunter;
    case 2:  return EDriverArchetype::PrecisionPace;
    case 0:
    default: return EDriverArchetype::Balanced;
    }
}

uint8 FDriverDNA::ToLegacyPersonality(EDriverArchetype InArchetype)
{
    switch (InArchetype)
    {
    case EDriverArchetype::ApexHunter:
    case EDriverArchetype::SwitchbackArtist:
    case EDriverArchetype::QualifyingCharger:
        return 1; // EAIPersonality::ApexHunter
    case EDriverArchetype::PrecisionPace:
    case EDriverArchetype::DefensiveWall:
    case EDriverArchetype::TireWhisperer:
        return 2; // EAIPersonality::PrecisionPace
    case EDriverArchetype::Balanced:
    case EDriverArchetype::Opportunist:
    default:
        return 0; // EAIPersonality::Balanced
    }
}

const TCHAR* FDriverDNA::ArchetypeName(EDriverArchetype InArchetype)
{
    switch (InArchetype)
    {
    case EDriverArchetype::ApexHunter:        return TEXT("Apex Hunter");
    case EDriverArchetype::PrecisionPace:     return TEXT("Precision Pace");
    case EDriverArchetype::DefensiveWall:     return TEXT("Defensive Wall");
    case EDriverArchetype::TireWhisperer:     return TEXT("Tire Whisperer");
    case EDriverArchetype::SwitchbackArtist:  return TEXT("Switchback Artist");
    case EDriverArchetype::QualifyingCharger: return TEXT("Qualifying Charger");
    case EDriverArchetype::Opportunist:       return TEXT("Opportunist");
    case EDriverArchetype::Balanced:
    default:                                  return TEXT("Balanced");
    }
}

const TCHAR* FDriverDNA::ArchetypeShortTag(EDriverArchetype InArchetype)
{
    switch (InArchetype)
    {
    case EDriverArchetype::ApexHunter:        return TEXT("V-BRAKER");
    case EDriverArchetype::PrecisionPace:     return TEXT("U-MOMENTUM");
    case EDriverArchetype::DefensiveWall:     return TEXT("IRON WALL");
    case EDriverArchetype::TireWhisperer:     return TEXT("TIRE CARE");
    case EDriverArchetype::SwitchbackArtist:  return TEXT("SWITCHBACK");
    case EDriverArchetype::QualifyingCharger: return TEXT("CHARGER");
    case EDriverArchetype::Opportunist:       return TEXT("OPPORTUNIST");
    case EDriverArchetype::Balanced:
    default:                                  return TEXT("STRATEGIST");
    }
}

bool FDriverDNA::ParseArchetype(const FString& Text, EDriverArchetype& OutArchetype)
{
    const FString Lower = Text.TrimStartAndEnd().ToLower();
    if (Lower == TEXT("balanced") || Lower == TEXT("strategist") || Lower == TEXT("neutral"))
    {
        OutArchetype = EDriverArchetype::Balanced;
        return true;
    }
    if (Lower == TEXT("apexhunter") || Lower == TEXT("apex-hunter") || Lower == TEXT("apex hunter")
        || Lower == TEXT("latebraker") || Lower == TEXT("aggressive"))
    {
        OutArchetype = EDriverArchetype::ApexHunter;
        return true;
    }
    if (Lower == TEXT("precisionpace") || Lower == TEXT("precision-pace") || Lower == TEXT("precision pace")
        || Lower == TEXT("momentum") || Lower == TEXT("smooth"))
    {
        OutArchetype = EDriverArchetype::PrecisionPace;
        return true;
    }
    if (Lower == TEXT("defensivewall") || Lower == TEXT("defensive-wall") || Lower == TEXT("wall"))
    {
        OutArchetype = EDriverArchetype::DefensiveWall;
        return true;
    }
    if (Lower == TEXT("tirewhisperer") || Lower == TEXT("tire-whisperer") || Lower == TEXT("whisperer"))
    {
        OutArchetype = EDriverArchetype::TireWhisperer;
        return true;
    }
    if (Lower == TEXT("switchbackartist") || Lower == TEXT("switchback-artist") || Lower == TEXT("switchback"))
    {
        OutArchetype = EDriverArchetype::SwitchbackArtist;
        return true;
    }
    if (Lower == TEXT("qualifyingcharger") || Lower == TEXT("qualifying-charger") || Lower == TEXT("charger"))
    {
        OutArchetype = EDriverArchetype::QualifyingCharger;
        return true;
    }
    if (Lower == TEXT("opportunist"))
    {
        OutArchetype = EDriverArchetype::Opportunist;
        return true;
    }
    return false;
}
}
