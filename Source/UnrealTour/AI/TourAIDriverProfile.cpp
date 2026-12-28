#include "TourAIDriverProfile.h"

namespace TourAI
{
FDriverDNA FDriverDNA::ForArchetype(EDriverArchetype InArchetype)
{
    // Consolidated 8-archetype FIA GT3 Driver DNA preset table (Item 355 RFC cleanup).
    static constexpr FDriverDNA ArchetypePresets[DriverArchetypeCount] = {
        // 0: Balanced (Tactical Strategist / Neutral baseline: LineStyleVU=0.0 preserves solo bit-for-bit)
        { EDriverArchetype::Balanced,          0.00, 0.68, 0.70, 0.65, 0.85, 0.75 },
        // 1: ApexHunter (V-Line late-braker)
        { EDriverArchetype::ApexHunter,       +0.75, 0.92, 0.88, 0.72, 0.75, 0.40 },
        // 2: PrecisionPace (U-Line momentum master)
        { EDriverArchetype::PrecisionPace,    -0.80, 0.45, 0.58, 0.50, 0.92, 0.90 },
        // 3: DefensiveWall (V-Line iron defender)
        { EDriverArchetype::DefensiveWall,    +0.45, 0.65, 0.62, 0.95, 0.82, 0.65 },
        // 4: TireWhisperer (U-Line proactive thermal master)
        { EDriverArchetype::TireWhisperer,    -0.55, 0.50, 0.65, 0.55, 0.88, 0.96 },
        // 5: SwitchbackArtist (V-Line late-apex cutback specialist)
        { EDriverArchetype::SwitchbackArtist, +0.80, 0.84, 0.88, 0.60, 0.78, 0.70 },
        // 6: QualifyingCharger (Early-stint sprinter)
        { EDriverArchetype::QualifyingCharger,-0.30, 0.95, 0.92, 0.68, 0.50, 0.28 },
        // 7: Opportunist (Aggressive late-braking passer)
        { EDriverArchetype::Opportunist,      -0.15, 0.88, 0.90, 0.48, 0.64, 0.62 }
    };
    const int32 Idx = int32(InArchetype);
    return (Idx >= 0 && Idx < DriverArchetypeCount) ? ArchetypePresets[Idx] : ArchetypePresets[0];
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
