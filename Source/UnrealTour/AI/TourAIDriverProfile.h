#pragma once

#include "CoreMinimal.h"
#include "TourAIRacecraftTypes.h"

namespace TourAI
{
    // 8 Named FIA GT3 Driver Archetypes spanning orthogonal 6-axis Driver DNA
    // with tight competitive FIA GT3 clean-air pace spread (0.20-0.50 s/lap).
    enum class EDriverArchetype : uint8
    {
        Balanced = 0,          // Tactical Strategist (Neutral baseline; preserves solo 3.0-B bit-for-bit)
        ApexHunter = 1,        // The Late-Braker (V-Line +0.75, high brake aggression & boldness)
        PrecisionPace = 2,     // The Momentum Master (U-Line -0.80, high composure & tire management)
        DefensiveWall = 3,     // The Defensive Wall (V-Line +0.45, maximum defense commitment)
        TireWhisperer = 4,     // The Tire Whisperer (U-Line -0.55, peak thermal management)
        SwitchbackArtist = 5,  // The Switchback Artist (V-Line +0.90, cutback / late-apex specialist)
        QualifyingCharger = 6, // The Qualifying Charger (U-Line -0.30, aggressive early, vulnerable under pressure/heat)
        Opportunist = 7,       // The Opportunist (Neutral-U -0.15, high boldness, low defense)
        Count = 8
    };

    inline constexpr int32 DriverArchetypeCount = int32(EDriverArchetype::Count);

    // Orthogonal 6-axis FIA GT3 Driver DNA vector (POD, trivially copyable, zero heap).
    // Every axis is causally wired into TourAITrajectorySolver, TourAITacticalPlanner,
    // TourAIManeuverEngine, and FRacingDriver (zero decorative/dead fields).
    struct FDriverDNA
    {
        EDriverArchetype Archetype = EDriverArchetype::Balanced;

        // Axis 1: Cornering line family geometry [-1.0 = U-Line rolling momentum .. 0.0 = Base .. +1.0 = V-Line late apex].
        double LineStyleVU = 0.0;
        // Axis 2: Braking depth, trail-braking exponent & inside dive willingness [0.0 .. 1.0].
        double BrakeAggression = 0.68;
        // Axis 3: Overtake commit threshold, outside sweep / side-by-side & 3-wide boldness [0.0 .. 1.0].
        double RacecraftBoldness = 0.70;
        // Axis 4: Proactive FIA one-move inside defense firmness & feint resistance [0.0 .. 1.0].
        double DefenseCommitment = 0.65;
        // Axis 5: Resistance to sustained rear-pressure cognitive stress & micro-mistakes [0.0 .. 1.0].
        double PressureComposure = 0.85;
        // Axis 6: Step 13 3-zone tire thermal management & dirty-air escape proactivity [0.0 .. 1.0].
        double TireManagement = 0.75;

        // Subtle iso-pace utilization trim calibrated purely within physical friction-circle margin
        // so the 7 AI rivals maintain authentic tight GT3 pack spread (0.20-0.50 s/lap).
        double IsoPaceTrimScale = 1.0;

        static FDriverDNA ForArchetype(EDriverArchetype InArchetype);
        static EDriverArchetype DefaultGridArchetype(int32 AiOrdinal);
        static EDriverArchetype FromLegacyPersonality(uint8 LegacyPersonality);
        static uint8 ToLegacyPersonality(EDriverArchetype InArchetype);
        static const TCHAR* ArchetypeName(EDriverArchetype InArchetype);
        static const TCHAR* ArchetypeShortTag(EDriverArchetype InArchetype);
        static bool ParseArchetype(const FString& Text, EDriverArchetype& OutArchetype);

        // Compute causal thermal management onset flash temperature (C) from TireManagement axis.
        // Anchored to real Step 13 Pirelli DHE MF6.2 FlashOverheatOnsetC = 125 C so normal braking
        // pulses do not falsely throttle healthy slicks while genuinely hot rubber triggers conservation.
        double ThermalFlashOnsetC() const
        {
            return FMath::Lerp(136.0, 122.0, FMath::Clamp(TireManagement, 0.0, 1.0));
        }

        // Compute causal thermal management onset bulk tread temperature (C) from TireManagement axis.
        double ThermalTreadOnsetC() const
        {
            return FMath::Lerp(107.0, 99.0, FMath::Clamp(TireManagement, 0.0, 1.0));
        }

        // Compute causal pressure vulnerability multiplier from PressureComposure axis.
        // Preserves strong ~2.7x differentiation (Charger vs PrecisionPace) while keeping
        // pack micro-mistakes realistic (4-10 per 3-lap 8-car race, strictly 0 in clean air).
        double PressureVulnerability() const
        {
            return FMath::Lerp(1.48, 0.54, FMath::Clamp(PressureComposure, 0.0, 1.0));
        }
    };
}
