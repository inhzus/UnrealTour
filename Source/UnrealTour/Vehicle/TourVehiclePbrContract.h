#pragma once

#include "CoreMinimal.h"

// Single Source of Truth (SSOT) for physical vehicle PBR finishes, autoclave satin
// carbon aero, dielectric specular law, and Tokuyoshi-Kaplanyan geometric Specular AA.
// Mirrored 1:1 in Tools/Vehicle/VehiclePbrConstants.py.
//
// Design Principle (Item 630 RFC):
// - Dielectric urethane clearcoat IOR n = 1.50 -> F0 = ((n-1)/(n+1))^2 = 0.04 -> UE Specular = 0.50.
// - Autoclave satin carbon aero & satin-matte (Magno/Frozen) finishes sit strictly above
//   Epic ReflectionQuality@3 MaxRoughnessToTraceClamp (0.36) so they never enter noisy
//   half-resolution 2-sample HWRT + RadianceCache traces.
enum class ETourPaintFinishClass : uint8
{
    GlossClearCoat,
    RaceVinylGloss,
    SatinMagno,
};

namespace TourVehiclePbr
{
    struct FTourPaintFinishSpec
    {
        float Coat = 0.85f;
        float CoatRoughness = 0.065f;
    };

    // Reference Epic [ReflectionQuality@3] r.Lumen.Reflections.MaxRoughnessToTraceClamp (DefaultScalability.ini).
    inline constexpr float EpicLumenMaxRoughnessRef = 0.36f;

    // 3 physical automotive finish classes (replaces 12 arbitrary per-paint literals).
    // P0-3: Crisp wet-lacquer automotive urethane clearcoat (0.025) & race vinyl gloss (0.042)
    // paired with decoupled clearcoat Specular AA so curved panels stay strictly below Epic
    // RadianceCache.MinRoughness (0.18) while SatinMagno & AutoclaveCarbon remain > 0.36.
    inline constexpr float GlossCoatWeight = 0.88f;
    inline constexpr float GlossCoatRoughness = 0.025f;       // Wet-lacquer automotive urethane clearcoat
    inline constexpr float RaceVinylCoatWeight = 0.80f;
    inline constexpr float RaceVinylCoatRoughness = 0.042f;   // Motorsport race livery gloss wrap/clearcoat
    inline constexpr float SatinMagnoCoatWeight = 0.25f;
    inline constexpr float SatinMagnoCoatRoughness = 0.38f;   // True satin/matte clearcoat (> Epic 0.36 clamp)

    // Autoclave satin prepreg carbon aero (dielectric epoxy resin, single-lobe satin, > Epic 0.36 clamp).
    inline constexpr float AutoclaveCarbonMetallic = 0.0f;
    inline constexpr float AutoclaveCarbonRoughness = 0.40f;
    inline constexpr float AutoclaveCarbonMinRoughness = 0.38f;
    inline constexpr float AutoclaveCarbonMaxRoughness = 0.54f;
    inline constexpr float AutoclaveCarbonClearCoat = 0.0f;
    inline constexpr float AutoclaveCarbonWetMinRoughness = 0.20f;

    // Dielectric Fresnel & continuous water-film constants.
    inline constexpr float DielectricSpecularDefault = 0.50f; // IOR 1.50 -> F0 = 0.04 -> UE Specular = 0.50
    inline constexpr float WaterFilmTargetRoughness = 0.04f;  // Continuous dielectric water film roughness

    // Shared Tokuyoshi & Kaplanyan (2019) screen-space geometric Specular AA parameters.
    inline constexpr float SpecularAAKappa = 0.50f;           // Half-pixel filter variance (basecoat & satin)
    inline constexpr float SpecularAATauMax = 0.18f;          // Variance clamp (basecoat & satin)
    inline constexpr float ClearCoatAAScale = 0.26f;          // P0-3: decoupled smooth lacquer coat AA scale
    inline constexpr float ClearCoatAATauMax = 0.014f;        // P0-3: keeps curved clearcoat <= 0.125 (< 0.18 RadianceCache)

    // Physical automotive aluminized convex side-mirror reflectance (~78-84% after soda-lime glass attenuation).
    inline constexpr FLinearColor MirrorReflectanceTint = FLinearColor(0.78f, 0.82f, 0.84f, 1.0f);

    static_assert(AutoclaveCarbonMinRoughness > EpicLumenMaxRoughnessRef,
        "AutoclaveSatinCarbon min roughness must stay strictly above Epic MaxRoughnessToTraceClamp (0.36).");
    static_assert(SatinMagnoCoatRoughness > EpicLumenMaxRoughnessRef,
        "SatinMagno coat roughness must stay strictly above Epic MaxRoughnessToTraceClamp (0.36).");

    inline constexpr FTourPaintFinishSpec ResolveFinishSpec(ETourPaintFinishClass FinishClass)
    {
        switch (FinishClass)
        {
        case ETourPaintFinishClass::RaceVinylGloss:
            return { RaceVinylCoatWeight, RaceVinylCoatRoughness };
        case ETourPaintFinishClass::SatinMagno:
            return { SatinMagnoCoatWeight, SatinMagnoCoatRoughness };
        case ETourPaintFinishClass::GlossClearCoat:
        default:
            return { GlossCoatWeight, GlossCoatRoughness };
        }
    }
} // namespace TourVehiclePbr
